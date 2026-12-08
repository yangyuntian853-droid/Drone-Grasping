"""Serve a local D405 and AUBO hardware dashboard."""

import argparse
from collections import deque
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
from pathlib import Path
from threading import Condition, Thread
from time import monotonic
from urllib.parse import parse_qs, urlsplit

import cv2
import numpy as np

from .aubo_monitor import RobotMonitor
from .d405 import FPS, HEIGHT, WIDTH, available_fps, open_camera, rgbd_frame
from .vision import TagCamera, robust_depth_point


NEAR_M, FAR_M = .07, .50
DEPTH_CONTRAST = 219 / (FAR_M - NEAR_M)
grays = np.arange(256, dtype=np.float32)
CONTEXT_PALETTE = np.stack((grays, .82 * grays, .66 * grays), axis=-1).astype(np.uint8)[:, None]


def preview_jpeg(color, depth_m):
    in_range = cv2.inRange(depth_m, NEAR_M, FAR_M)
    normalized = cv2.convertScaleAbs(depth_m, alpha=-DEPTH_CONTRAST, beta=25 + DEPTH_CONTRAST * FAR_M)
    depth_color = cv2.applyColorMap(normalized, cv2.COLORMAP_INFERNO)
    # Limit the gray-blue contrast of distant readings to preserve the near-range scale.
    context_depth = cv2.min(cv2.max(depth_m, FAR_M), FAR_M + 4)
    context_levels = cv2.convertScaleAbs(context_depth, alpha=-20, beta=112 + 20 * FAR_M)
    context = cv2.applyColorMap(context_levels, CONTEXT_PALETTE)
    colored = cv2.copyTo(context, cv2.compare(depth_m, 0, cv2.CMP_GT))
    cv2.copyTo(depth_color, in_range, colored)
    ok, jpeg = cv2.imencode(".jpg", np.concatenate((color, colored), axis=1),
                            [cv2.IMWRITE_JPEG_QUALITY, 82])
    if not ok:
        raise RuntimeError("Could not encode the RGB-D preview.")
    return jpeg.tobytes(), cv2.countNonZero(in_range) / depth_m.size


def mark_tag(detector, color, depth, intrinsics):
    corners, ids, _ = detector.detectMarkers(color)
    if ids is None:
        return "missing", None
    matches = np.flatnonzero(ids.ravel() == 0)
    if len(matches) != 1:
        return ("multiple" if len(matches) else "missing"), None
    index = int(matches[0])
    uv = corners[index].reshape(4, 2)
    unit_square = np.float32([[0, 0], [1, 0], [1, 1], [0, 1]])
    mapping = cv2.getPerspectiveTransform(unit_square, uv)
    center = cv2.perspectiveTransform(np.float32([[[.5, .5]]]), mapping)[0, 0]
    point = robust_depth_point(depth, center, intrinsics)
    border = (220, 238, 126) if point is not None else (80, 185, 255)
    cv2.aruco.drawDetectedMarkers(color, [corners[index]], ids[index:index + 1], border)
    return ("depth", float(point[2] * 1000)) if point is not None else ("rgb", None)


class Preview:
    def __init__(self, serial):
        self.serial = serial
        self.changed = Condition()
        self.revision = 0
        self.closed = False
        self.running = True
        self.phase = "starting"
        self.fps = FPS
        self.rates = []
        self.usb = None
        self.error = None
        self.sequence = 0
        self.frame = None
        self.worker = Thread(target=self.run, name="D405 capture", daemon=True)

    def state(self):
        with self.changed:
            return {
                "phase": self.phase, "fps": self.fps, "rates": self.rates[:],
                "width": WIDTH, "height": HEIGHT, "usb": self.usb, "error": self.error,
            }

    def request(self, fps, running):
        with self.changed:
            if type(fps) is not int or type(running) is not bool:
                raise ValueError("Provide an integer fps and a boolean running setting.")
            if fps not in (self.rates or [self.fps]):
                raise ValueError("The D405 does not support that RGB-D frame rate.")
            if (fps, running) != (self.fps, self.running) or self.phase == "error":
                self.fps, self.running = fps, running
                self.phase = "starting" if running else "stopping"
                self.error = self.frame = None
                self.revision += 1
                self.changed.notify_all()
            return self.state()

    def frame_after(self, after):
        with self.changed:
            self.changed.wait_for(
                lambda: self.closed or self.phase in ("paused", "error")
                or (self.frame is not None and self.frame[0] > after),
                timeout=1.2,
            )
            if self.frame is not None and self.frame[0] > after:
                return self.frame

    def close(self):
        with self.changed:
            self.closed = True
            self.changed.notify_all()
        self.worker.join()

    def run(self):
        handled = -1
        while True:
            with self.changed:
                self.changed.wait_for(lambda: self.closed or self.revision != handled)
                if self.closed:
                    return
                handled = self.revision
                if not self.running:
                    self.phase = "paused"
                    self.changed.notify_all()
                    continue
                fps = self.fps
            try:
                rates = available_fps(self.serial)
                if not rates:
                    raise RuntimeError("No common 640×480 RGB-D frame rate reported by the camera.")
                with self.changed:
                    if self.closed or self.revision != handled:
                        continue
                    self.rates = rates
                    if fps not in rates:
                        fps = self.fps = min(rates, key=lambda rate: abs(rate - fps))
                self.capture(fps, handled)
            except (ImportError, RuntimeError, OSError, cv2.error) as error:
                with self.changed:
                    if self.revision == handled:
                        self.phase = "error"
                        self.frame = None
                        self.error = str(error)
                        self.changed.notify_all()

    def capture(self, fps, revision):
        timestamps = deque()
        previous_domain = None
        with open_camera(self.serial, fps, warmup_frames=5) as (pipe, align, maps, calibration):
            detector = TagCamera("d405_wrist").detector
            intrinsics = np.asarray(calibration["algorithm_input"]["K"])
            last_pair = monotonic()
            while True:
                with self.changed:
                    if self.closed or self.revision != revision:
                        return
                pair = rgbd_frame(pipe.wait_for_frames(1500), align, maps, fps)
                if pair is None:
                    if monotonic() - last_pair > 3:
                        raise RuntimeError("No synchronized RGB and depth frames received.")
                    continue
                color, depth, timestamp, domain, offset = pair
                last_pair = monotonic()
                if domain != previous_domain or (timestamps and timestamp <= timestamps[-1]):
                    timestamps.clear()
                    previous_domain = domain
                timestamps.append(timestamp)
                while len(timestamps) > 2 and timestamp - timestamps[0] > 1000:
                    timestamps.popleft()
                observed = 1000 * (len(timestamps) - 1) / (timestamp - timestamps[0]) if len(timestamps) > 1 else None
                tag, tag_z = mark_tag(detector, color, depth, intrinsics)
                jpeg, coverage = preview_jpeg(color, depth)
                with self.changed:
                    if self.closed or self.revision != revision:
                        return
                    self.sequence += 1
                    self.usb = calibration["usb"]
                    self.phase = "live"
                    self.frame = self.sequence, jpeg, observed, coverage, offset, tag, tag_z
                    self.changed.notify_all()


def serve(port, serial, robot_host="192.168.192.88", robot_source_ip="192.168.192.55", robot_name="rob1"):
    preview = Preview(serial)
    robot = RobotMonitor(robot_host, robot_source_ip, robot_name)
    web = Path(__file__).parent / "web"
    assets = {
        "/": ("d405.html", "text/html; charset=utf-8"),
        "/d405.css": ("d405.css", "text/css; charset=utf-8"),
        "/d405.js": ("d405.js", "text/javascript; charset=utf-8"),
    }
    pages = {route: ((web / name).read_bytes(), mime) for route, (name, mime) in assets.items()}
    hosts = {f"127.0.0.1:{port}", f"localhost:{port}"}

    class Handler(BaseHTTPRequestHandler):
        protocol_version = "HTTP/1.1"

        def log_message(self, *args):
            pass

        def send(self, payload=b"", mime="application/json", status=200, headers=()):
            if not isinstance(payload, bytes):
                payload = json.dumps(payload, allow_nan=False).encode()
            self.send_response(status)
            self.send_header("Content-Type", mime)
            self.send_header("Content-Length", str(len(payload)))
            self.send_header("Cache-Control", "no-store")
            self.send_header("X-Content-Type-Options", "nosniff")
            self.send_header("Cross-Origin-Resource-Policy", "same-origin")
            self.send_header("Content-Security-Policy",
                             "default-src 'self'; object-src 'none'; frame-ancestors 'none'; base-uri 'none'")
            for name, value in headers:
                self.send_header(name, value)
            try:
                self.end_headers()
                self.wfile.write(payload)
            except (ConnectionResetError, BrokenPipeError, ConnectionAbortedError):
                self.close_connection = True

        def allow(self):
            host = self.headers.get("Host")
            origin = self.headers.get("Origin")
            if host in hosts and origin in (None, f"http://{host}"):
                return True
            self.close_connection = True
            self.send({"error": "Local preview only."}, status=403)
            return False

        def do_GET(self):
            if not self.allow():
                return
            route = urlsplit(self.path)
            if route.path in pages:
                self.send(*pages[route.path])
            elif route.path == "/api/status":
                self.send(preview.state())
            elif route.path == "/api/robot":
                self.send(robot.state())
            elif route.path == "/api/frame":
                try:
                    after = int(parse_qs(route.query).get("after", ["0"])[0])
                except ValueError:
                    self.send({"error": "Invalid frame sequence."}, status=400)
                    return
                frame = preview.frame_after(after)
                if frame is None:
                    self.send(status=204)
                    return
                number, jpeg, fps, coverage, offset, tag, tag_z = frame
                self.send(jpeg, "image/jpeg", headers=(
                    ("X-Frame-Sequence", str(number)),
                    ("X-Observed-FPS", "" if fps is None else f"{fps:.2f}"),
                    ("X-Depth-Coverage", f"{coverage:.5f}"),
                    ("X-Pair-Offset-MS", f"{offset:.3f}"),
                    ("X-Tag-State", tag),
                    ("X-Tag-Z-MM", "" if tag_z is None else f"{tag_z:.1f}"),
                ))
            else:
                self.send({"error": "Not found."}, status=404)

        def do_POST(self):
            if not self.allow():
                return
            if self.path != "/api/settings":
                self.send({"error": "Not found."}, status=404)
                return
            try:
                length = int(self.headers.get("Content-Length", 0))
                if self.headers.get_content_type() != "application/json" or not 0 < length <= 1024:
                    self.close_connection = True
                    raise ValueError("Expected a small JSON request.")
                settings = json.loads(self.rfile.read(length))
                if not isinstance(settings, dict):
                    raise ValueError("Expected a JSON object.")
                result = preview.request(settings.get("fps"), settings.get("running"))
            except ValueError as error:
                self.send({"error": str(error)}, status=400)
            else:
                self.send(result)

    with ThreadingHTTPServer(("127.0.0.1", port), Handler) as server:
        preview.worker.start()
        robot.worker.start()
        print(f"D405 + AUBO monitor: http://127.0.0.1:{port}", flush=True)
        try:
            server.serve_forever()
        except KeyboardInterrupt:
            pass
        finally:
            robot.close()
            preview.close()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", type=int, default=8766)
    parser.add_argument("--serial")
    parser.add_argument("--robot-host", default="192.168.192.88")
    parser.add_argument("--robot-source-ip", default="192.168.192.55",
                        help="Local Ethernet IPv4; pass an empty string to use the system route.")
    parser.add_argument("--robot-name", default="rob1")
    args = parser.parse_args()
    if not 1 <= args.port <= 65535:
        parser.error("Choose a port between 1 and 65535.")
    serve(args.port, args.serial, args.robot_host, args.robot_source_ip, args.robot_name)


if __name__ == "__main__":
    main()

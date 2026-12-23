"""Serve a local D405 and AUBO hardware dashboard."""

import argparse
from collections import deque
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import os
from pathlib import Path
import socket
from threading import Condition, Lock, Thread
from time import monotonic, time
from urllib.parse import parse_qs, urlsplit

if __name__ == "__main__":
    # Keep small MPC matrix operations from spawning competing BLAS workers.
    # Scope defaults to this server process, respecting explicit overrides.
    os.environ.setdefault("OPENBLAS_NUM_THREADS", "1")
    os.environ.setdefault("OMP_NUM_THREADS", "1")

import cv2
import numpy as np

from .aubo_monitor import RobotMonitor
from .aubo_calibration import DEFAULT_DIR
from .aubo_demo import DEFAULT_DIR as DEFAULT_DEMO_DIR, DemoSession
from .d405 import FPS, HEIGHT, WIDTH, available_fps, open_camera, rgbd_frame
from .pick_control import PickSession
from .pick_vision import TagFrame, tag_corners
from .zone_mpc import zone_outline
from .aubo_target import SUPPORTED_CLOCKS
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


TAG_INTERIOR = np.array([(x, y) for x in np.linspace(.16, .84, 21)
                         for y in np.linspace(.16, .84, 21)], dtype=np.float32).reshape(1, -1, 2)
DEPTH_NEIGHBORS = np.array([(x, y) for x in (-1, 0, 1) for y in (-1, 0, 1)])


def tag_depth_support(depth, mapping, corners, center_z):
    xy = np.rint(cv2.perspectiveTransform(TAG_INTERIOR, mapping)[0]).astype(int)
    if np.any(xy < 1) or np.any(xy >= [depth.shape[1] - 1, depth.shape[0] - 1]):
        return None
    neighbors = xy[:, None, :] + DEPTH_NEIGHBORS[None, :, :]
    depths = depth[neighbors[:, :, 1], neighbors[:, :, 0]]
    usable = np.isfinite(depths) & (depths >= .07) & (depths <= .50) & (np.abs(depths - center_z) < .035)
    counts = np.count_nonzero(usable, axis=1)
    ordered = np.sort(np.where(usable, depths, np.inf), axis=1)
    zz = ordered[np.arange(len(xy)), np.maximum(0, (counts - 1) // 2)]
    valid = counts >= 5
    points = xy[valid]
    if len(np.unique(points, axis=0)) < 24 or np.any(np.ptp(points, axis=0) < .42 * np.ptp(corners, axis=0)):
        return None
    return np.column_stack((points, zz[valid]))


def mark_tag(detector, color, depth, intrinsics):
    matches, uv = tag_corners(detector, color)
    if uv is None:
        return ("multiple" if len(matches) else "missing"), None, None, None
    unit_square = np.float32([[0, 0], [1, 0], [1, 1], [0, 1]])
    mapping = cv2.getPerspectiveTransform(unit_square, uv)
    center = cv2.perspectiveTransform(np.float32([[[.5, .5]]]), mapping)[0, 0]
    point = robust_depth_point(depth, center, intrinsics)
    border = (220, 238, 126) if point is not None else (80, 185, 255)
    cv2.aruco.drawDetectedMarkers(color, [uv.reshape(1, 4, 2)], np.array([[0]], np.int32), border)
    if point is None:
        return "rgb", None, uv, None
    z = float(point[2])
    return "depth", z, uv, tag_depth_support(depth, mapping, uv, z)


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
        self.depth_tag_count = 0
        self.frame = None
        self.encode_lock = Lock()
        self.encoded = None
        self.tag_frames = deque(maxlen=12)
        self.worker = Thread(target=self.run, name="D405 capture", daemon=True)

    def state(self):
        with self.changed:
            latest = self.tag_frames[-1] if self.tag_frames else None
            return {
                "phase": self.phase, "fps": self.fps, "rates": self.rates[:],
                "width": WIDTH, "height": HEIGHT, "usb": self.usb, "error": self.error,
                "capture_age_ms": round((time()-latest.stamp)*1000, 1) if latest else None,
                "tag_depth_valid": latest is not None and latest.depth is not None,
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
                self.tag_frames.clear()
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
            if self.frame is None or self.frame[0] <= after:
                return None
        # The capture loop publishes the tag immediately. JPEG and depth
        # colourisation run only for preview clients, outside the capture lock.
        with self.encode_lock:
            with self.changed:
                frame = self.frame
                if frame is None or frame[0] <= after:
                    return None
                revision = self.revision
            number, color, depth, observed, offset, tag, z, corners = frame
            if self.encoded is None or self.encoded[0] != number:
                jpeg, coverage = preview_jpeg(color, depth)
                self.encoded = number, jpeg, observed, coverage, offset, tag, z, corners
            with self.changed:
                if not self.closed and self.phase == "live" and self.revision == revision:
                    return self.encoded

    def tag_before(self, stamp):
        with self.changed:
            if self.phase == "live":
                return next((tag for tag in reversed(self.tag_frames) if tag.stamp <= stamp), None)

    def tag_counts(self):
        with self.changed:
            return self.sequence, self.depth_tag_count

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
                        self.tag_frames.clear()
                        self.error = str(error)
                        self.changed.notify_all()
                        if not self.changed.wait_for(lambda: self.closed or self.revision != handled, timeout=2.):
                            handled = -1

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
                clock_changed = domain != previous_domain or (timestamps and timestamp <= timestamps[-1])
                if clock_changed:
                    timestamps.clear()
                    previous_domain = domain
                timestamps.append(timestamp)
                while len(timestamps) > 2 and timestamp - timestamps[0] > 1000:
                    timestamps.popleft()
                observed = 1000 * (len(timestamps) - 1) / (timestamp - timestamps[0]) if len(timestamps) > 1 else None
                tag, tag_z, corners, support = mark_tag(detector, color, depth, intrinsics)
                with self.changed:
                    if self.closed or self.revision != revision:
                        return
                    self.sequence += 1
                    if tag == "depth":
                        self.depth_tag_count += 1
                    self.usb = calibration["usb"]
                    self.phase = "live"
                    self.error = None
                    self.frame = (self.sequence, color, depth, observed, offset, tag,
                                  None if tag_z is None else tag_z * 1000, corners)
                    if clock_changed:
                        self.tag_frames.clear()
                    if domain in SUPPORTED_CLOCKS and -.015 <= time() - timestamp / 1000 <= .20:
                        self.tag_frames.append(TagFrame(timestamp / 1000, calibration["serial"],
                                                        intrinsics, corners, tag_z, support))
                    self.changed.notify_all()


class LocalMonitorServer(ThreadingHTTPServer):
    def server_bind(self):
        if hasattr(socket, "SO_EXCLUSIVEADDRUSE"):
            self.allow_reuse_address = False
            self.socket.setsockopt(socket.SOL_SOCKET, socket.SO_EXCLUSIVEADDRUSE, 1)
        super().server_bind()


def serve(port, serial, robot_host="192.168.192.88", robot_source_ip="192.168.192.55",
          robot_name="rob1", calibration=DEFAULT_DIR, demo_directory=DEFAULT_DEMO_DIR, fps=FPS):
    preview = Preview(serial)
    preview.fps = fps
    robot = RobotMonitor(robot_host, robot_source_ip, robot_name)
    pickup = PickSession(preview, robot, robot_host, robot_source_ip, robot_name, calibration)
    demos = DemoSession(demo_directory)
    command_lock = Lock()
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
            elif route.path == "/api/pick":
                self.send(pickup.state())
            elif route.path == "/api/mpc-compare":
                try:
                    self.send(Path("outputs/d405/mpc-compare.json").read_bytes())
                except FileNotFoundError:
                    self.send({"error": "请先运行 python -m capture_sim.mpc_compare 生成对照数据。"}, status=404)
            elif route.path == "/api/mpc-replay":
                try:
                    self.send(Path("outputs/d405/mpc-replay.json").read_bytes())
                except FileNotFoundError:
                    self.send({"error": "请先运行 python -m capture_sim.mpc_replay 生成离线数据。"}, status=404)
            elif route.path == "/api/demo":
                self.send(demos.state())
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
                number, jpeg, fps, coverage, offset, tag, tag_z, corners = frame
                extra = ()
                if tag == "depth" and corners is not None and parse_qs(route.query).get("zone") == ["1"]:
                    extra = (("X-Zone-Outline", json.dumps(zone_outline(corners), allow_nan=False)),)
                self.send(jpeg, "image/jpeg", headers=(
                    *extra,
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
            if self.path not in ("/api/settings", "/api/pick", "/api/demo"):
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
                action = settings.get("action")
                if self.path == "/api/pick" and action == "stop":
                    result = pickup.action(action, settings.get("mode", "tracking"))
                elif self.path == "/api/settings":
                    result = pickup.settings(settings.get("fps"), settings.get("running"))
                else:
                    with command_lock:
                        if self.path == "/api/pick":
                            if demos.state()["active"]:
                                raise ValueError("请先结束 AuboSim 演示，再开始实机抓取。")
                            result = pickup.action(action, settings.get("mode", "tracking"))
                        else:
                            if action != "stop" and pickup.state()["active"]:
                                raise ValueError("实机抓取正在运行，请先等待本轮结束。")
                            result = demos.action(action, settings.get("example"))
            except ValueError as error:
                self.send({"error": str(error)}, status=400)
            else:
                self.send(result)

    with LocalMonitorServer(("127.0.0.1", port), Handler) as server:
        preview.worker.start()
        robot.worker.start()
        print(f"D405 + AUBO monitor: http://127.0.0.1:{port}", flush=True)
        try:
            server.serve_forever()
        except KeyboardInterrupt:
            pass
        finally:
            pickup.close()
            demos.close()
            robot.close()
            preview.close()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", type=int, default=8766)
    parser.add_argument("--fps", type=int, choices=(5, 15, 30, 60, 90), default=FPS,
                        help="Initial camera rate, adjusted to available profiles at connection.")
    parser.add_argument("--serial")
    parser.add_argument("--robot-host", default="192.168.192.88")
    parser.add_argument("--robot-source-ip", default="192.168.192.55",
                        help="Local Ethernet IPv4; pass an empty string to use the system route.")
    parser.add_argument("--robot-name", default="rob1")
    parser.add_argument("--calibration", type=Path, default=DEFAULT_DIR)
    parser.add_argument("--official-demo-dir", type=Path, default=DEFAULT_DEMO_DIR,
                        help="Directory of the original C++ AuboSim demo executables")
    args = parser.parse_args()
    if not 1 <= args.port <= 65535:
        parser.error("Choose a port between 1 and 65535.")
    serve(args.port, args.serial, args.robot_host, args.robot_source_ip, args.robot_name, args.calibration,
          args.official_demo_dir, fps=args.fps)


if __name__ == "__main__":
    # Avoid an OpenCV worker burst on every 640x480 frame in the servo process.
    cv2.setNumThreads(1)
    main()

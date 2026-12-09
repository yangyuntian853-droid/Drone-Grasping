"""Convert live D405 tag observations to the GitHub AUBO TARGET_V1 format."""

import argparse
from collections import deque
from http.client import HTTPException
import json
from pathlib import Path
import socket
import time

import cv2
import numpy as np

from .aubo_calibration import DEFAULT_DIR, add_robot_options, flange_transform
from .aubo_rpc import AuboRpc
from .d405 import FPS, open_camera, rgbd_frame
from .handeye import FlangePoseBuffer, camera_pose, rigid_transform
from .vision import D405_TAG_OFFSET_M, TagCamera


LOOPBACK_TARGET = ("127.0.0.1", 55001)
SUPPORTED_CLOCKS = {"timestamp_domain.system_time", "timestamp_domain.global_time"}


def target_packet(sequence, stamp, position, velocity, sigma, normal):
    values = [stamp, *position, *velocity, sigma, *normal]
    if (len(values) != 11 or not np.isfinite(values).all()
            or not 0 < sigma <= .1 or np.linalg.norm(velocity) > 1.
            or np.linalg.norm(normal - np.array([0., -1., 0.])) > .05):
        return None
    fields = " ".join(f"{value:.9g}" for value in values[1:])
    return f"TARGET_V1 {sequence} {stamp:.6f} {fields}\n".encode("ascii")


def flange_sample(rpc, robot, buffer):
    start = time.time()
    pose = rpc(f"{robot}.RobotState.getToolPose")
    finish = time.time()
    if 0 < finish - start <= .020:
        buffer.add((start + finish) / 2, flange_transform(pose))


def stream_targets(args, calibration, rpc):
    handeye = rigid_transform(calibration["T_flange_camera"])
    if calibration["robot"] != args.robot or calibration["controller"] != args.host:
        raise ValueError("Hand-eye calibration belongs to a different robot or controller.")
    residual = calibration.get("holdout", calibration["fit"])["position_rms_mm"] / 1000
    if not np.isfinite(residual) or residual < 0:
        raise ValueError("Invalid hand-eye position residual.")
    offset = np.asarray(args.tag_to_center_mm) / 1000
    if not np.isfinite(offset).all():
        raise ValueError("Tag-to-target offset must be finite.")
    size = calibration["tag_mm"] / 1000
    if not np.isfinite(size) or size <= 0:
        raise ValueError("Invalid tag size in the hand-eye calibration.")
    if args.robot not in rpc("getRobotNames"):
        raise RuntimeError("Requested robot was not found on the controller.")

    buffer = FlangePoseBuffer(max_gap=.080, capacity=30)
    points = deque(maxlen=6)
    first_sequence = sequence = time.time_ns()
    previous_stamp = 0.
    start_clock_difference = time.time() - time.monotonic()
    with open_camera(calibration["camera_serial"]) as (pipe, align, maps, camera):
        detector = TagCamera("d405_wrist", spatial=True, tag_size_m=size)
        detector.K = np.asarray(camera["algorithm_input"]["K"])
        detector.set_pose(np.eye(4))
        flange_sample(rpc, args.robot, buffer)
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sender:
            while True:
                frames = pipe.wait_for_frames(5000)
                flange_sample(rpc, args.robot, buffer)
                pair = rgbd_frame(frames, align, maps, FPS)
                if pair is None:
                    continue
                color, detector.depth_image, stamp_ms, domain, _ = pair
                if domain not in SUPPORTED_CLOCKS:
                    raise RuntimeError(f"D405 timestamp domain {domain} is not on the host clock.")
                stamp = stamp_ms / 1000
                now = time.time()
                if abs(now - time.monotonic() - start_clock_difference) > .05:
                    raise RuntimeError("Host clock changed during vision publishing.")
                if stamp <= previous_stamp or not -.02 <= now - stamp <= .20:
                    continue
                previous_stamp = stamp
                try:
                    base_camera = camera_pose(buffer.at(stamp), handeye)
                except ValueError:
                    continue

                detection = detector.detect(color, .003)
                if detection is None or not all(np.isfinite(value).all() for value in detection):
                    continue
                center, covariance, rotation, _ = detection
                tag_center = center + rotation @ D405_TAG_OFFSET_M
                object_in_camera = tag_center + rotation @ offset
                position = base_camera[:3, :3] @ object_in_camera + base_camera[:3, 3]
                normal = -(base_camera[:3, :3] @ rotation[:, 1])
                if points and stamp - points[-1][0] > .12:
                    points.clear()
                points.append((stamp, position))
                if len(points) < 3:
                    continue
                times = np.array([sample[0] - stamp for sample in points])
                times -= times.mean()
                positions = np.stack([sample[1] for sample in points])
                velocity = (times @ positions) / (times @ times)
                sigma = np.sqrt(np.linalg.eigvalsh(covariance)[-1] + residual**2)
                packet = target_packet(sequence, stamp, position, velocity, sigma, normal)
                if packet is None or time.time() - stamp > .20:
                    continue
                if args.send:
                    sender.sendto(packet, LOOPBACK_TARGET)
                elif (sequence - first_sequence) % 30 == 0:
                    print(packet.decode("ascii").rstrip(), flush=True)
                sequence += 1


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    add_robot_options(parser)
    parser.add_argument("--calibration", type=Path, default=DEFAULT_DIR / "calibration.json")
    parser.add_argument("--tag-to-center-mm", type=float, nargs=3, required=True,
                        metavar=("X", "Y", "Z"), help="Measured tag-to-object-centre offset in tag axes.")
    parser.add_argument("--send", action="store_true", help="Send live packets on loopback UDP 55001.")
    args = parser.parse_args()
    try:
        calibration = json.loads(args.calibration.read_text(encoding="utf-8"))
        print("Publishing to 127.0.0.1:55001" if args.send else "Printing observations locally",
              flush=True)
        stream_targets(args, calibration, AuboRpc(args.host, args.source_ip))
    except KeyboardInterrupt:
        return
    except (HTTPException, ImportError, KeyError, OSError, ValueError, RuntimeError, cv2.error) as error:
        parser.exit(1, f"Target publisher stopped: {error}\n")


if __name__ == "__main__":
    main()

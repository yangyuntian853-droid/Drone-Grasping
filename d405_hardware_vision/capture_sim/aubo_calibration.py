"""Read AUBO I/O or collect and solve stationary eye-in-hand calibration pairs."""

import argparse
from datetime import datetime, timezone
from http.client import HTTPException
from itertools import combinations
import json
from pathlib import Path

import cv2
import numpy as np

from .aubo_io import SUCTION_OUTPUTS
from .aubo_rpc import AuboRpc
from .d405 import capture
from .handeye import rigid_transform


DEFAULT_DIR = Path("outputs/d405/handeye")


def add_robot_options(parser):
    parser.add_argument("--host", default="192.168.192.88")
    parser.add_argument("--source-ip", default="192.168.192.55",
                        help="Local address of the direct robot Ethernet link.")
    parser.add_argument("--robot", default="rob1")


def flange_transform(pose):
    """AUBO getToolPose flange XYZ metres and RPY radians (ZYX composition)."""
    values = np.asarray(pose, dtype=float)
    if values.shape != (6,) or not np.isfinite(values).all():
        raise ValueError("Expected finite AUBO flange XYZ/RPY.")
    roll, pitch, yaw = values[3:]
    rx, _ = cv2.Rodrigues(np.array([roll, 0., 0.]))
    ry, _ = cv2.Rodrigues(np.array([0., pitch, 0.]))
    rz, _ = cv2.Rodrigues(np.array([0., 0., yaw]))
    return transform(rz @ ry @ rx, values[:3])


def transform(rotation, position):
    matrix = np.eye(4)
    matrix[:3, :3], matrix[:3, 3] = rotation, np.asarray(position).reshape(3)
    return rigid_transform(matrix)


def mean_pose(poses):
    u, _, vt = np.linalg.svd(np.mean(poses[:, :3, :3], axis=0))
    rotation = u @ np.diag([1., 1., np.linalg.det(u @ vt)]) @ vt
    return transform(rotation, np.median(poses[:, :3, 3], axis=0))


def pose_errors(reference, poses):
    position = np.linalg.norm(poses[:, :3, 3] - reference[:3, 3], axis=1)
    rotation = reference[:3, :3].T @ poses[:, :3, :3]
    cosine = (np.trace(rotation, axis1=1, axis2=2) - 1) / 2
    return position, np.arccos(np.clip(cosine, -1., 1.))


def read_io(rpc, robot):
    prefix = f"{robot}.IoControl"
    count = rpc(f"{prefix}.getStandardDigitalOutputNum")
    if type(count) is not int or count <= 0:
        raise RuntimeError("The controller did not report any standard digital outputs.")
    report = {
        "standard_output_count": count,
        "standard_digital_inputs_bitmask": rpc(f"{prefix}.getStandardDigitalInputs"),
        "physical_valve_wiring": "not verified by IO state",
    }
    for index, name in SUCTION_OUTPUTS.items():
        if index < count:
            report[f"{name}_logical_state"] = rpc(f"{prefix}.getStandardDigitalOutput", index)
            report[f"{name}_runstate_assignment"] = rpc(f"{prefix}.getStandardDigitalOutputRunstate", index)
    return report


def collect_pair(args, rpc):
    robot_state = f"{args.robot}.RobotState"
    if rpc(f"{robot_state}.isSteady") is not True:
        raise RuntimeError("Hold the robot stationary before collecting a calibration pair.")
    start = flange_transform(rpc(f"{robot_state}.getToolPose"))
    report = capture(args)
    finish = flange_transform(rpc(f"{robot_state}.getToolPose"))
    position, angle = pose_errors(start, finish[None])
    if (rpc(f"{robot_state}.isSteady") is not True
            or position[0] > .001 or angle[0] > np.deg2rad(.25)):
        raise RuntimeError("The flange changed during the capture. Repeat at rest.")

    rows = report["observations"]
    if len(rows) < 5:
        raise RuntimeError(f"Only {len(rows)} usable AprilTag poses. At least five are needed.")
    tag_poses = np.stack([
        transform(row["R_camera_body"], row["tag_center_camera_m"]) for row in rows
    ])
    mean_tag = mean_pose(tag_poses)
    scatter, rotation = pose_errors(mean_tag, tag_poses)
    return {
        "camera_serial": report["camera_serial"],
        "controller": args.host,
        "robot": args.robot,
        "tag_mm": args.tag_mm,
        "holdout": args.holdout,
        "T_base_flange": mean_pose(np.stack([start, finish])).tolist(),
        "T_camera_tag": mean_tag.tolist(),
        "tag_detections": len(rows),
        "tag_position_p95_mm": float(np.percentile(scatter, 95) * 1000),
        "tag_angle_p95_deg": float(np.rad2deg(np.percentile(rotation, 95))),
    }


def solve_pairs(pairs):
    if not pairs:
        raise ValueError("No calibration pair files found.")
    identity = ("camera_serial", "controller", "robot", "tag_mm")
    metadata = {key: pairs[0][key] for key in identity}
    if any(pair[key] != value for pair in pairs for key, value in metadata.items()):
        raise ValueError("Calibration pairs must use the same camera, robot and tag size.")
    flange, tag = (
        np.stack([rigid_transform(pair[key]) for pair in pairs])
        for key in ("T_base_flange", "T_camera_tag")
    )
    held = np.array([pair.get("holdout", False) for pair in pairs], dtype=bool)
    train = ~held
    if train.sum() < 3:
        raise ValueError("At least three different training poses are required.")
    handeye = solve_handeye(flange[train], tag[train])
    base_tags = flange @ handeye @ tag
    fixed_tag = mean_pose(base_tags[train])
    position_error, angle_error = pose_errors(fixed_tag, base_tags)
    result = {**metadata, "T_flange_camera": handeye.tolist(),
              "T_base_fixed_tag": fixed_tag.tolist()}
    for label, mask in (("fit", train), ("holdout", held)):
        if mask.any():
            result[label] = {
                "pairs": int(mask.sum()),
                "position_rms_mm": float(np.sqrt(np.mean(position_error[mask]**2)) * 1000),
                "angle_rms_deg": float(np.rad2deg(np.sqrt(np.mean(angle_error[mask]**2)))),
            }
    return result


def solve_handeye(flange, tag):
    # Park's AX=XB rotation-log fit also works in the OpenCV 5.0 Python wheel,
    # which does not expose calibrateHandEye.
    indices = list(combinations(range(len(flange)), 2))
    a = np.stack([np.linalg.solve(flange[j], flange[i]) for i, j in indices])
    b = np.stack([tag[j] @ np.linalg.inv(tag[i]) for i, j in indices])
    alpha, beta = (
        np.stack([cv2.Rodrigues(pose[:3, :3])[0].ravel() for pose in poses])
        for poses in (a, b)
    )
    if min(np.linalg.svd(axes, compute_uv=False)[1] for axes in (alpha, beta)) < np.deg2rad(1):
        raise ValueError("The training views need clearly different rotation axes.")
    u, _, vt = np.linalg.svd(alpha.T @ beta)
    rotation = u @ np.diag([1., 1., np.linalg.det(u @ vt)]) @ vt
    lhs = (np.eye(3) - a[:, :3, :3]).reshape(-1, 3)
    rhs = (a[:, :3, 3] - b[:, :3, 3] @ rotation.T).ravel()
    position, _, rank, _ = np.linalg.lstsq(lhs, rhs, rcond=None)
    if rank < 3:
        raise ValueError("The training views do not determine the camera translation.")
    return transform(rotation, position)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    actions = parser.add_subparsers(dest="command", required=True)
    io = actions.add_parser("io", help="Read DO00 and the input bitmask.")
    add_robot_options(io)
    collect = actions.add_parser("capture", help="Capture one stationary flange/tag pair.")
    add_robot_options(collect)
    collect.add_argument("--serial")
    collect.add_argument("--tag-mm", type=float, required=True)
    collect.add_argument("--frames", type=int, default=30)
    collect.add_argument("--holdout", action="store_true")
    collect.add_argument("--output", type=Path)
    solve = actions.add_parser("solve", help="Calculate T_flange_camera offline.")
    solve.add_argument("--samples", type=Path, default=DEFAULT_DIR / "samples")
    solve.add_argument("--output", type=Path, default=DEFAULT_DIR / "calibration.json")
    args = parser.parse_args()

    try:
        if args.command == "solve":
            result = solve_pairs([json.loads(path.read_text(encoding="utf-8"))
                                  for path in sorted(args.samples.glob("*.json"))])
        else:
            rpc = AuboRpc(args.host, args.source_ip)
            if args.robot not in rpc("getRobotNames"):
                raise RuntimeError("Requested robot was not found on the controller.")
            if args.command == "io":
                print(json.dumps(read_io(rpc, args.robot), indent=2))
                return
            if args.frames < 5 or not np.isfinite(args.tag_mm) or args.tag_mm <= 0:
                parser.error("Provide a positive tag size and at least five frames.")
            stamp = datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%S%fZ")
            args.output = args.output or DEFAULT_DIR / "samples" / f"{stamp}.json"
            # Reuse the existing D405 observation path and its camera calibration.
            args.command, args.noise_mm, args.reference_mm = "observe", 3., None
            result = collect_pair(args, rpc)

        encoded = json.dumps(result, indent=2, allow_nan=False)
        args.output.parent.mkdir(parents=True, exist_ok=True)
        with args.output.open("x", encoding="utf-8") as stream:
            stream.write(encoded + "\n")
        print(encoded)
        print(args.output)
    except (HTTPException, ImportError, KeyError, OSError, ValueError, RuntimeError, cv2.error) as error:
        parser.exit(1, f"Calibration operation failed: {error}\n")


if __name__ == "__main__":
    main()

"""Read-only D405 capture for the existing RGB-D AprilTag estimator."""

import argparse
from contextlib import contextmanager
import json
from pathlib import Path

import cv2
import numpy as np

from .vision import D405_TAG_OFFSET_M, TagCamera


WIDTH, HEIGHT, FPS = 640, 480, 30


def camera_matrix(intrinsics):
    return np.array([
        [intrinsics.fx, 0., intrinsics.ppx],
        [0., intrinsics.fy, intrinsics.ppy],
        [0., 0., 1.],
    ])


def describe_intrinsics(intrinsics):
    return {
        "K": camera_matrix(intrinsics).tolist(),
        "distortion_model": str(intrinsics.model),
        "distortion_coefficients": list(intrinsics.coeffs),
    }


def rectification_maps(rs, intrinsics):
    # Use the same lens projection as SDK alignment. Inverse Brown-Conrady
    # coefficients from this camera cannot be treated as OpenCV coefficients.
    coordinates = np.array([
        rs.rs2_project_point_to_pixel(intrinsics, [
            (x - intrinsics.ppx) / intrinsics.fx,
            (y - intrinsics.ppy) / intrinsics.fy,
            1.,
        ])
        for y in range(intrinsics.height)
        for x in range(intrinsics.width)
    ], dtype=np.float32).reshape(intrinsics.height, intrinsics.width, 2)
    return coordinates[:, :, 0].copy(), coordinates[:, :, 1].copy()


def select_device(rs, context, serial):
    candidates = [
        device for device in context.query_devices()
        if "D405" in device.get_info(rs.camera_info.name)
        and (serial is None or device.get_info(rs.camera_info.serial_number) == serial)
    ]
    if len(candidates) != 1:
        raise RuntimeError(f"Expected one matching D405, found {len(candidates)}. Check USB or specify --serial.")
    return candidates[0]


def available_fps(serial=None):
    import pyrealsense2 as rs

    device = select_device(rs, rs.context(), serial)
    rates = {rs.stream.color: set(), rs.stream.depth: set()}
    formats = {rs.stream.color: rs.format.bgr8, rs.stream.depth: rs.format.z16}
    for sensor in device.query_sensors():
        for profile in sensor.get_stream_profiles():
            kind = profile.stream_type()
            if kind in rates and profile.format() == formats[kind]:
                video = profile.as_video_stream_profile()
                if (video.width(), video.height()) == (WIDTH, HEIGHT):
                    rates[kind].add(profile.fps())
    return sorted(rates[rs.stream.color] & rates[rs.stream.depth])


@contextmanager
def open_camera(serial, fps=FPS, warmup_frames=15):
    import pyrealsense2 as rs

    context = rs.context()
    camera = select_device(rs, context, serial)
    pipe = rs.pipeline(context)
    config = rs.config()
    config.enable_device(camera.get_info(rs.camera_info.serial_number))
    config.enable_stream(rs.stream.depth, WIDTH, HEIGHT, rs.format.z16, fps)
    config.enable_stream(rs.stream.color, WIDTH, HEIGHT, rs.format.bgr8, fps)
    profile = pipe.start(config)
    try:
        device = profile.get_device()
        color_profile = profile.get_stream(rs.stream.color).as_video_stream_profile()
        depth_profile = profile.get_stream(rs.stream.depth).as_video_stream_profile()
        color_intrinsics = color_profile.get_intrinsics()
        depth_intrinsics = depth_profile.get_intrinsics()
        extrinsics = depth_profile.get_extrinsics_to(color_profile)
        scale = device.first_depth_sensor().get_depth_scale()
        if not np.isfinite(scale) or scale <= 0:
            raise RuntimeError("The SDK did not provide a positive finite depth scale.")

        transform = np.eye(4)
        transform[:3, :3] = np.asarray(extrinsics.rotation).reshape(3, 3, order="F")
        transform[:3, 3] = extrinsics.translation
        calibration = {
            "source": "active_device_sdk",
            "model": device.get_info(rs.camera_info.name),
            "serial": device.get_info(rs.camera_info.serial_number),
            "firmware": device.get_info(rs.camera_info.firmware_version),
            "usb": device.get_info(rs.camera_info.usb_type_descriptor),
            "sdk": rs.__version__,
            "stream": {"width": WIDTH, "height": HEIGHT, "fps": fps, "color": "BGR8", "depth": "Z16"},
            "color_raw": describe_intrinsics(color_intrinsics),
            "depth_raw": describe_intrinsics(depth_intrinsics),
            "T_color_depth_m": transform.tolist(),
            "depth_scale_m_per_unit": scale,
            "algorithm_input": {
                "frame": "color_optical_xyz",
                "K": camera_matrix(color_intrinsics).tolist(),
                "distortion_coefficients": [0.] * 5,
                "depth_unit": "m",
            },
        }
        maps = rectification_maps(rs, color_intrinsics)
        align = rs.align(rs.stream.color)
        for _ in range(warmup_frames):
            pipe.wait_for_frames(5000)
        yield pipe, align, maps, calibration
    finally:
        pipe.stop()


def rgbd_frame(frames, align, maps, fps):
    raw_depth, raw_color = frames.get_depth_frame(), frames.get_color_frame()
    if not raw_depth or not raw_color:
        return None
    domain = raw_color.get_frame_timestamp_domain()
    timestamp = raw_color.get_timestamp()
    offset = abs(timestamp - raw_depth.get_timestamp())
    if raw_depth.get_frame_timestamp_domain() != domain or offset > 500 / fps:
        return None

    aligned = align.process(frames)
    depth_frame, color_frame = aligned.get_depth_frame(), aligned.get_color_frame()
    if not depth_frame or not color_frame:
        return None
    color = cv2.remap(np.asanyarray(color_frame.get_data()), *maps, cv2.INTER_LINEAR)
    depth = cv2.remap(np.asanyarray(depth_frame.get_data()), *maps, cv2.INTER_NEAREST)
    depth_m = depth.astype(np.float32) * depth_frame.get_units()
    if color.shape[:2] != depth_m.shape:
        raise RuntimeError("Color and depth dimensions differ after rectification.")
    return color, depth_m, timestamp, str(domain), offset


def capture(args):
    with open_camera(args.serial) as (pipe, align, maps, calibration):
        detector = TagCamera("d405_wrist", spatial=True, tag_size_m=args.tag_mm / 1000)
        detector.K = np.asarray(calibration["algorithm_input"]["K"])
        detector.set_pose(np.eye(4))
        timestamps, offsets, in_range, valid_depths, observations = [], [], [], [], []
        clock = None
        for _ in range(args.frames):
            pair = rgbd_frame(pipe.wait_for_frames(5000), align, maps, FPS)
            if pair is None:
                continue
            color, depth_m, timestamp, domain, offset = pair
            if timestamps and (domain != clock or timestamp <= timestamps[-1]):
                continue
            clock = domain
            timestamps.append(timestamp)
            offsets.append(offset)
            in_range.append(float(np.mean((depth_m >= .07) & (depth_m <= .50))))
            valid_depths.append(float(np.mean(depth_m > 0)))
            if args.command == "observe":
                detector.depth_image = depth_m
                result = detector.detect(color, args.noise_mm / 1000)
                if result is None or not all(np.isfinite(value).all() for value in result):
                    continue
                center, covariance, rotation, error = result
                observations.append({
                    "capture_time_s": (timestamp - timestamps[0]) / 1000,
                    "camera_timestamp_ms": timestamp,
                    "body_center_camera_m": center.tolist(),
                    "tag_center_camera_m": (center + rotation @ D405_TAG_OFFSET_M).tolist(),
                    "covariance_m2": covariance.tolist(),
                    "R_camera_body": rotation.tolist(),
                    "reprojection_rmse_px": error,
                })

    if len(timestamps) < 2 or not any(valid_depths):
        raise RuntimeError("No usable sequence of paired RGB-D frames. Check the USB connection and scene.")
    capture_stats = {
        "attempted_frames": args.frames,
        "paired_frames": len(timestamps),
        "color_timestamp_domain": clock,
        "observed_fps": 1000 * (len(timestamps) - 1) / (timestamps[-1] - timestamps[0]),
        "max_color_depth_offset_ms": max(offsets),
        "median_nonzero_depth_fraction": float(np.median(valid_depths)),
        "median_depth_fraction_between_70_and_500_mm": float(np.median(in_range)),
    }
    if args.command == "probe":
        return {**calibration, "capture_check": capture_stats}

    capture_stats["tag_detections"] = len(observations)
    if observations:
        capture_stats["median_tag_z_mm"] = float(np.median([
            row["tag_center_camera_m"][2] * 1000 for row in observations
        ]))
        if args.reference_mm is not None:
            capture_stats["reference_tag_z_mm"] = args.reference_mm
            capture_stats["median_tag_z_error_mm"] = capture_stats["median_tag_z_mm"] - args.reference_mm
    return {
        "camera_serial": calibration["serial"],
        "algorithm_input": calibration["algorithm_input"],
        "tag_size_mm": args.tag_mm,
        "capture_check": capture_stats,
        "observations": observations,
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("command", choices=("probe", "observe", "marker"))
    parser.add_argument("--serial")
    parser.add_argument("--frames", default=90, type=int)
    parser.add_argument("--tag-mm", default=60., type=float)
    parser.add_argument("--noise-mm", default=3., type=float, help="Conservative measurement noise input to TagCamera.")
    parser.add_argument("--reference-mm", type=float, help="Independent measurement of stationary tag-centre optical Z.")
    parser.add_argument("--output", type=Path)
    args = parser.parse_args()
    if (args.frames < 2 or not np.isfinite([args.tag_mm, args.noise_mm]).all()
            or args.tag_mm <= 0 or args.noise_mm <= 0):
        parser.error("Provide at least two frames and positive, finite tag size and noise values.")
    if args.reference_mm is not None and (args.command != "observe" or not 70 <= args.reference_mm <= 500):
        parser.error("--reference-mm is only for observe and must be in the 70–500 mm working range.")

    output = args.output or Path("outputs/d405") / {
        "probe": "calibration.json", "observe": "observations.json", "marker": "apriltag_36h11_id0.png",
    }[args.command]
    output.parent.mkdir(parents=True, exist_ok=True)
    try:
        if args.command == "marker":
            dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11)
            marker = cv2.aruco.generateImageMarker(dictionary, 0, 600)
            marker = cv2.copyMakeBorder(marker, 100, 100, 100, 100, cv2.BORDER_CONSTANT, value=255)
            output.write_bytes(cv2.imencode(".png", marker)[1].tobytes())
        else:
            report = capture(args)
            output.write_text(json.dumps(report, indent=2, allow_nan=False) + "\n", encoding="utf-8")
            print(json.dumps(report["capture_check"], indent=2))
    except (ImportError, RuntimeError, OSError) as error:
        parser.exit(1, f"D405 operation failed: {error}\n")
    print(output)


if __name__ == "__main__":
    main()

"""D405 tag observations in the same coordinate frame as the pickup reference."""

from dataclasses import dataclass
from datetime import datetime
import json

import cv2
import numpy as np

from .aubo_io import SUCTION_OUTPUTS
from .handeye import rigid_transform


@dataclass(frozen=True)
class TagFrame:
    stamp: float  # host epoch, exposure time
    serial: str
    intrinsics: np.ndarray
    corners: np.ndarray | None
    depth: float | None
    depth_support: np.ndarray | None = None


def tag_corners(detector, image):
    corners, ids, _ = detector.detectMarkers(image)
    if ids is None:
        return (), None
    matches = np.flatnonzero(ids.ravel() == 0)
    return matches, corners[int(matches[0])].reshape(4, 2) if len(matches) == 1 else None


def depth_plane_scores(rotations, positions, support, intrinsics):
    """Compare planar PnP candidates against aligned depth inside the marker."""
    rays = np.column_stack(((support[:, 0] - intrinsics[0, 2]) / intrinsics[0, 0],
                            (support[:, 1] - intrinsics[1, 2]) / intrinsics[1, 1],
                            np.ones(len(support))))
    scores = []
    for rvec, position in zip(rotations, positions, strict=True):
        normal = cv2.Rodrigues(rvec)[0][:, 2]
        denominators = rays @ normal
        if np.any(np.abs(denominators) < .25):
            scores.append(np.inf)
            continue
        residual = support[:, 2] - (position.ravel() @ normal) / denominators
        # The centre depth supplies the absolute distance. Here only the slope matters.
        scores.append(float(np.percentile(np.abs(residual - np.median(residual)), 75)))
    return np.array(scores)


def depth_plane_pose(corners, depth, intrinsics, size, support, rgb_normals):
    """Lift the corners onto a measured plane when RGB poses are ambiguous."""
    def rays(pixels):
        return np.column_stack(((pixels[:, 0] - intrinsics[0, 2]) / intrinsics[0, 0],
                                (pixels[:, 1] - intrinsics[1, 2]) / intrinsics[1, 1],
                                np.ones(len(pixels))))

    grid = rays(support)
    inverse_z = 1 / support[:, 2]
    weights = np.ones(len(grid))
    for _ in range(3):
        model, _, rank, _ = np.linalg.lstsq(grid * weights[:, None], inverse_z * weights, rcond=None)
        predictions = grid @ model
        if rank != 3 or np.any(predictions <= 0):
            return None
        residual = np.abs(support[:, 2] - 1 / predictions)
        weights = np.sqrt(.0025 / np.maximum(.0025, residual))
    if np.percentile(residual, 75) > .004:
        return None

    corners_rays = rays(corners)
    denominators = corners_rays @ model
    if np.any(denominators <= 0):
        return None
    lifted = corners_rays / denominators[:, None]
    sides = np.linalg.norm(lifted - np.roll(lifted, 1, axis=0), axis=1)
    if np.any(np.abs(sides - size) > .12 * size):
        return None
    right = (lifted[1] - lifted[0]) + (lifted[2] - lifted[3])
    up = (lifted[0] - lifted[3]) + (lifted[1] - lifted[2])
    x = right / np.linalg.norm(right)
    y = np.cross(up, x)
    y /= np.linalg.norm(y)
    if y[2] < .45 or max(y @ normal for normal in rgb_normals) < np.cos(np.deg2rad(8)):
        return None

    mapping = cv2.getPerspectiveTransform(np.float32([[0, 0], [1, 0], [1, 1], [0, 1]]),
                                          np.float32(corners))
    center = cv2.perspectiveTransform(np.float32([[[.5, .5]]]), mapping)[0]
    center_ray = rays(center)[0]
    if abs(1 / (center_ray @ model) - depth) > .006:
        return None
    result = np.eye(4)
    result[:3, :3] = np.column_stack((x, y, np.cross(x, y)))
    result[:3, 3] = center_ray * depth
    return result


def moving_tag_position(estimate, depth, intrinsics, support):
    """Reduce far-range depth jitter using the observed tag normal and interior pixels."""
    if depth <= .180 or support is None or len(support) < 24:
        return estimate
    normal = estimate[:3, 1]
    ray = estimate[:3, 3] / depth
    denominator = ray @ normal
    if denominator <= .35:
        return None
    # Each point on the tag plane yields a centre depth. Correct for tilt before
    # taking the median so uneven depth coverage cannot bias the centre downhill.
    xy = (support[:, :2] - intrinsics[:2, 2]) / intrinsics.diagonal()[:2]
    depths = support[:, 2] * (xy @ normal[:2] + normal[2]) / denominator
    center = np.median(depths)
    if (not np.isfinite(depths).all() or not .07 <= center <= .50
            or abs(center - depth) > .009 or np.median(np.abs(depths - center)) > .005):
        return None
    # Fade back to the calibrated centre measurement before the contact checks.
    weight = min(1., (depth - .180) / .070)
    pose = estimate.copy()
    pose[:3, 3] = ray * (depth + weight * (center - depth))
    return pose


def _agree_after_refinement(square, corners, intrinsics, rotations, positions, options):
    """Near frontal views, both IPPE seeds can converge to the same RGB solution."""
    solutions = [cv2.solvePnPRefineLM(square, corners, intrinsics, None,
                                     rotations[j].copy(), positions[j].copy()) for j in options]
    (r1, t1), (r2, t2) = solutions
    if not all(np.isfinite(v).all() for v in (r1, t1, r2, t2)):
        return False
    relative = cv2.Rodrigues(r1)[0] @ cv2.Rodrigues(r2)[0].T
    if np.linalg.norm(cv2.Rodrigues(relative)[0]) > np.deg2rad(1) or np.linalg.norm(t1 - t2) > .001:
        return False
    projected = cv2.projectPoints(square, r1, t1, intrinsics, None)[0].reshape(4, 2)
    return np.max(np.linalg.norm(projected - corners.reshape(4, 2), axis=1)) <= .8


def camera_tag(corners, depth, intrinsics, size, depth_support=None, *, refine_ambiguous=False):
    if corners is None or depth is None or not .07 <= depth <= .50:
        return None
    s = size / 2
    square = np.array([[-s, s, 0], [s, s, 0], [s, -s, 0], [-s, -s, 0]])
    # IPPE expects +Y up and +Z out. Our tag frame uses +Z up and +Y in.
    tag_axes = np.array([[1, 0, 0], [0, 0, 1], [0, -1, 0]])
    _, rotations, positions, errors = cv2.solvePnPGeneric(
        square, corners, intrinsics, None, flags=cv2.SOLVEPNP_IPPE_SQUARE,
    )
    if errors is None or not len(errors):
        return None
    ranked = np.argsort(errors.ravel())
    i = ranked[0]
    rvec, position = rotations[i], positions[i]
    verify_depth = False
    if not np.isfinite(errors[i, 0]) or errors[i, 0] > 2.6:
        return None
    if len(ranked) > 1 and errors[ranked[1], 0] - errors[i, 0] < .30:
        other = cv2.Rodrigues(rotations[ranked[1]])[0]
        first = cv2.Rodrigues(rvec)[0]
        if np.linalg.norm(cv2.Rodrigues(other @ first.T)[0]) > .12:
            if depth_support is None or len(depth_support) < 24:
                return None
            options = ranked[:2]
            # Avoid estimating tilt from noisy single-frame depth when both refined
            # solutions agree. Still check the chosen slope against the depth data.
            if not (refine_ambiguous and _agree_after_refinement(
                    square, corners, intrinsics, rotations, positions, options)):
                if .14 <= depth <= .35:
                    plane_pose = depth_plane_pose(corners, depth, intrinsics, size, depth_support,
                                                  [-first[:, 2], -other[:, 2]])
                    if plane_pose is not None:
                        return plane_pose
                scores = depth_plane_scores([rotations[j] for j in options], [positions[j] for j in options],
                                            depth_support, intrinsics)
                winner, loser = np.argsort(scores)
                if (scores[winner] > .004 or scores[loser] - scores[winner] < .0008
                        or scores[winner] > .80 * scores[loser]):
                    return None
                i = options[winner]
                if errors[i, 0] > 2.6:
                    return None
                rvec, position = rotations[i], positions[i]
            verify_depth = True
    rvec, position = cv2.solvePnPRefineLM(square, corners, intrinsics, None, rvec, position)
    if verify_depth and not depth_plane_scores([rvec], [position], depth_support, intrinsics)[0] <= .004:
        return None
    z = position[2, 0]
    rotation = cv2.Rodrigues(rvec)[0] @ tag_axes
    if (not np.isfinite(position).all() or not np.isfinite(rotation).all()
            or z <= 0 or abs(z - depth) > max(.014, depth * .065)
            or rotation[2, 1] < .45):
        return None
    result = np.eye(4)
    result[:3, :3] = rotation
    result[:3, 3] = (position * (depth / z)).ravel()
    return result


class PickupCalibration:
    def __init__(self, directory, host, robot):
        handeye = json.loads((directory / "calibration.json").read_text(encoding="utf-8"))
        pickup = json.loads((directory / "pickup-in-tag-frame.json").read_text(encoding="utf-8"))
        if (handeye["controller"] != host or handeye["robot"] != robot
                or pickup["robot"] != robot or handeye["camera_serial"] != pickup["camera_serial"]):
            raise ValueError("手眼和抓取标定必须属于当前控制柜、机械臂和相机。")
        size_mm = pickup["tag_black_border_mm"]
        if (pickup["tag_family"] != "36h11" or pickup["tag_id"] != 0
                or size_mm != handeye["tag_mm"] or not 0 < size_mm <= 200):
            raise ValueError("抓取标定需要相同尺寸的 AprilTag 36h11 ID 0。")
        grip = pickup["gripper"]
        names = grip.get("standard_digital_outputs", [grip.get("standard_digital_output")])
        if names not in ([SUCTION_OUTPUTS[0]], list(SUCTION_OUTPUTS.values())) or grip["grip_when_high"] is not True:
            raise ValueError("抓取标定需要使用高电平开启吸盘电磁阀。")
        self.tcp_offset = pickup["tcp_offset_as_reported_m_rad"]
        if self.tcp_offset != [0.] * 6:
            raise ValueError("当前抓取标定要求控制柜使用零 TCP 偏置。")
        self.serial = pickup["camera_serial"]
        self.size = size_mm / 1000
        self.depth = pickup["pickup_reference_camera_tag_z_mm"] / 1000
        self.position_rms_mm = handeye.get("holdout", {}).get("position_rms_mm")
        self.flange_camera = rigid_transform(handeye["T_flange_camera"])
        self.camera_flange = np.linalg.inv(self.flange_camera)
        stamp = datetime.fromisoformat(pickup["reference_capture_utc"]).strftime("%Y%m%dT%H%M%S%fZ")
        path = directory / f"pickup-reference-{stamp}.jpg"
        if not path.is_file():
            raise ValueError("找不到标定对应的抓取参考图像。")
        image = cv2.imdecode(np.frombuffer(path.read_bytes(), dtype=np.uint8), cv2.IMREAD_COLOR)
        if image is None or image.shape[:2] != (480, 1280):
            raise ValueError("抓取参考图像需要包含 640×480 的 D405 彩色画面和深度预览。")
        self.reference = image[:, :640].copy()

    def tag_to_pick(self, intrinsics, detector):
        _, corners = tag_corners(detector, self.reference)
        reference = camera_tag(corners, self.depth, intrinsics, self.size)
        if reference is None:
            raise RuntimeError("当前相机内参无法重建已标定的抓取参考。")
        return np.linalg.inv(reference) @ self.camera_flange

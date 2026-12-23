"""Fixed plate, contact-free, projected references for the hover MPC."""
from math import atan2, cos, degrees, radians, sin

import cv2
import numpy as np

from .moving_board import HoverIntercept


PLATE_MM = 200
TAG_MM = 60
# This is a tracking tolerance around the calibrated reference, not a seal
# footprint. Cup diameter, baseline and eccentricity are not calibrated.
HALF = PLATE_MM / 1000 * .10
YAW = radians(12)
GLOBAL_SHIFT = .090
GLOBAL_TURN = radians(25)


class HoverZone:
    """Use tag X/Z for planar freedom, -Y for the outward surface normal."""

    def __init__(self, tag_to_pick, tag_size):
        if not np.isclose(tag_size, TAG_MM / 1000, atol=1e-6, rtol=0):
            raise ValueError("区域档要求 200 mm 方板正中固定黑框 60 mm 的 ID 0。")
        self.mount = tag_to_pick.copy()
        self.inverse = np.linalg.inv(self.mount)
        self.mount_arm = self.mount[:3, 3]

    def coordinates(self, nominal, flange):
        # Reconstruct both tag frames from the same calibrated flange offset.
        # The virtual frame is where the tag would sit at nominal contact.
        tag = nominal @ self.inverse
        rel = tag[:3, :3].T @ flange[:3, :3] @ self.inverse[:3, :3]
        offset = tag[:3, :3].T @ (flange[:3, 3] - tag[:3, 3]) - rel @ self.mount_arm
        twist = atan2(rel[2, 0] - rel[0, 2], rel[0, 0] + rel[2, 2])
        return tag, offset, twist

    def project(self, nominal, flange):
        """Project onto a moving rectangle and the closest allowed in-plane twist."""
        tag, offset, twist = self.coordinates(nominal, flange)
        a = min(YAW, max(-YAW, twist))
        c, s = cos(a), sin(a)
        # Rotate around the tag centre, not around the wrist. The lever arm
        # needs the same rotation as the flange even for a stationary plate.
        shift = np.clip(offset, -HALF, HALF)
        shift[1] = 0.
        tag[:3, 3] += tag[:3, :3] @ shift
        tag[:3, :3] = tag[:3, :3] @ np.array([[c, 0., -s], [0., 1., 0.], [s, 0., c]])
        return tag @ self.mount

    def metrics(self, nominal, flange):
        _, offset, twist = self.coordinates(nominal, flange)
        return dict(zone_x_mm=round(float(offset[0])*1000, 1),
                    zone_z_mm=round(float(offset[2])*1000, 1),
                    zone_yaw_deg=round(degrees(twist), 1),
                    zone_error_mm=round(float(np.linalg.norm(
                        np.maximum(np.abs(offset[[0, 2]]) - HALF, 0.)))*1000, 1))

    def check_clearance(self, nominal, flange, normal, floor=HoverIntercept.FLOOR):
        # Keep the virtual contact plane clear even if the tilted wrist's
        # flange-to-flange distance alone would look sufficient.
        delta = flange[:3, 3] - nominal[:3, 3]
        arm = self.inverse[:3, 3]
        gap = (delta + (flange[:3, :3] - nominal[:3, :3]) @ arm) @ normal
        if not gap >= floor:
            raise RuntimeError(f"区域参考点法向间隙 {gap*1000:.1f} mm，低于 {floor*1000:g} mm。")


class RollingAnchor:
    """A local gate moves only after a fresh, close, successfully checked span."""

    def __init__(self, initial, zone, *, continuous=False):
        self.initial = self.local = initial.copy()
        self.zone = zone
        self.continuous = continuous
        self.count = 0
        self.last_stamp = None

    def guard(self, target, source="目标位姿"):
        # Only the board reference can roll. The flange origin lives separately.
        reference = self.local if self.continuous else self.initial
        distance, turn = HoverIntercept.errors(reference, target)
        tag_delta = (target @ self.zone.inverse)[:3, 3] - (reference @ self.zone.inverse)[:3, 3]
        tag_distance = np.linalg.norm(tag_delta)
        if self.continuous:
            if not (distance <= .045 and tag_distance <= .045 and turn <= radians(14)):
                raise RuntimeError(f"{source}超出滚动参考范围。标定目标 {distance*1000:.1f} mm，"
                                   f"标签中心 {tag_distance*1000:.1f} mm，转角 {degrees(turn):.1f}°，"
                                   "局部上限 45 mm / 14°。")
        elif not (distance <= GLOBAL_SHIFT and tag_distance <= GLOBAL_SHIFT and turn <= GLOBAL_TURN):
            raise RuntimeError("区域档超出本轮全局边界，标签中心或标定目标位移超过 90 mm，或转角超过 25°。")
        return distance, turn

    def advance(self, target, actual, normal, moving, accepted, *, goal=None):
        self.guard(target)
        if (not accepted or not moving.ready or not moving.position_error <= .004
                or not moving.angle_error <= radians(3) or not np.isfinite(moving.stamp)
                or (self.last_stamp is not None and moving.stamp <= self.last_stamp)):
            return
        distance, turn = HoverIntercept.errors(self.local, target)
        if distance < .015 and turn < radians(5):
            return
        if goal is None:
            goal = HoverIntercept.hover(self.zone.project(target, actual), normal)
        lag, rotation = HoverIntercept.errors(actual, goal)
        if lag <= .015 and rotation <= radians(6):
            self.local = target.copy()
            self.last_stamp = moving.stamp
            self.count += 1


def zone_outline(uv):
    """Same-frame projection for display only. Leave the detector input untouched."""
    unit = np.float32([[0, 0], [1, 0], [1, 1], [0, 1]])
    mapping = cv2.getPerspectiveTransform(unit, np.float32(uv).reshape(4, 2))
    square = .5 + (unit - .5) * (2 * HALF * 1000 / TAG_MM)
    return cv2.perspectiveTransform(square[None, :, :], mapping)[0].round(1).tolist()

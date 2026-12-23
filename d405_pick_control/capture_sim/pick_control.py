"""Continuous eye-in-hand approach for the calibrated D405/AUBO pickup."""

from collections import Counter, deque
from concurrent.futures import ThreadPoolExecutor
from copy import copy
from dataclasses import dataclass
from http.client import HTTPException
import logging
from math import atan2, degrees, exp, hypot, radians, sqrt
from pathlib import Path
from threading import Event, Lock, Thread
from time import perf_counter as monotonic
from time import sleep, time

import cv2
import numpy as np

from .adaptive_mpc import AdaptiveForecast, JointSpline, SUBSTEPS
from .aubo_calibration import flange_transform
from .aubo_feedback import MotionFeedback
from .aubo_io import SUCTION_OUTPUTS, suction_output_states
from .aubo_rpc import AuboRpc, AuboRpcError
from .aubo_sdk import AuboSdkMotion
from .d405 import WIDTH, HEIGHT
from .github_follow import FINE_ENTRY_DISTANCE, GithubFollow
from .handeye import FlangePoseBuffer
from .hover_mpc import ArmModel, HoverMPC, PLAN_BUDGET
from .moving_board import APPROACH_SPEED, APPROACH_TURN_SPEED, FAST_FOLLOW_GAP, HoverIntercept, MovingBoard
from .pick_vision import PickupCalibration, camera_tag, moving_tag_position
from .vision import TagCamera
from .zone_mpc import HoverZone, RollingAnchor
from .dynamic_mpc import DynamicSpeed


PERIOD = .060
SERVO_TICK = PERIOD / SUBSTEPS
DUAL_TICK_TOLERANCE = .008
DUAL_WAIT_SLICE = .003
DUAL_PLAN_RESERVE = PLAN_BUDGET + .010  # Keep time for IK and independent guards.
DUAL_REFRESH_LIMIT = .020
DUAL_START_TIMEOUT = .500
MOTION_RPC_TIMEOUT = .140
LOG = logging.getLogger(__name__)
MAX_FRAME_AGE = .16
OBSERVATION_PERIOD = .040
STABLE_OBSERVATION_PERIOD = .025
OBSERVATION_WINDOW = .35
FAR_OBSERVATION_WINDOW = .80
STABLE_POSITION_LIMIT = .005
STABLE_ANGLE_LIMIT = radians(3)
CONTACT_DEPTH_LIMIT = .007
CONTACT_POSITION_LIMIT = .004
CONTACT_ANGLE_LIMIT = radians(3)
MOVING_HOLD_GAP = .012
MOVING_CAPTURE_DWELL = .18
FIXED_SUCTION_GAP = .005
FIXED_SUCTION_LATERAL = .004
FIXED_SUCTION_ANGLE = radians(4)
JOINT_REFERENCE_RATE = 8.  # s^-1, critically damped joint trajectory reference
# At 60 ms and |goal - reference| <= .045 rad the follow-only filter's
# worst-case discrete acceleration and jerk stay below .58 and 8.1, even
# with alternating IK leads. See the impulse-response regression test.
FOLLOW_REFERENCE_RATE = 5.3
FOLLOW_TRANSLATION_GAIN = 1.25
FOLLOW_MAX_LEAD = .010  # metres, including board-velocity feedforward
DYNAMIC_MODES = ("mpc_dynamic", "mpc_rolling")
ZONE_MODES = ("mpc_zone", *DYNAMIC_MODES)
DUAL_MODES = ("mpc_adaptive", *ZONE_MODES)
FAST_MODES = ("mpc_fast", *ZONE_MODES)
MPC_MODES = ("mpc", "mpc_fast", *DUAL_MODES)
FOLLOW_MODES = ("intercept", *MPC_MODES)
JOINT_SPEED_LIMIT = .20
JOINT_ACCEL_LIMIT = .65
JOINT_JERK_LIMIT = 11.
IK_JOINT_CHANGE_LIMIT = .045
IK_STEP_SCALES = (1., .5, .25)
GITHUB_JOINT_SPEED_LIMIT = .23
GITHUB_JOINT_REFERENCE_RATE = 8.3
GITHUB_SPEED = .015
GITHUB_ANGULAR_SPEED = .09
GITHUB_LOOKAHEAD = .20
MOVING_PLAN_PERIOD = 2 * PERIOD
MOVING_STEP = GITHUB_SPEED * GITHUB_LOOKAHEAD
MOVING_TURN = GITHUB_ANGULAR_SPEED * GITHUB_LOOKAHEAD
SETTLE_SPEED = .012
SETTLE_TIME = .15
LINE_ACCELERATION = .025
LINE_ANGULAR_ACCELERATION = .15
LINE_ANGULAR_SPEED = .08
LINE_START_TIMEOUT = 1.2
PREPOSITION_SPEED = .030
SUCTION_SETTLE_TIME = .35
ALIGN_GAP = .035
MAX_REACH = .24
MAX_START_LATERAL = .070
MAX_START_ANGLE = radians(25)
NEAR_START_GAP = .020
NEAR_START_LATERAL = .010
NEAR_START_ANGLE = radians(6)
MAX_PREPOSITION_TRAVEL = .30
MAX_PREPOSITION_ANGLE = radians(55)
PREPOSITION_GAPS = (.065, .085, .11, .15, .19, .22)
COARSE_PREPOSITION_GAPS = (.190, .220)
MIN_COARSE_PROGRESS = .035
PREPOSITION_OFFSETS = ((0., 0.), (.040, 0.), (-.040, 0.), (0., .040), (0., -.040))
ALTERNATE_HOVER_GAPS = (.085, .070, .060, .055)


def limited(vector, maximum):
    length = np.linalg.norm(vector)
    return vector if length <= maximum else vector * (maximum / length)


def rotation_error(target, actual):
    return cv2.Rodrigues(target[:3, :3] @ actual[:3, :3].T)[0].ravel()


def pose_values(matrix):
    r = matrix[:3, :3]
    return [*matrix[:3, 3], atan2(r[2, 1], r[2, 2]),
            atan2(-r[2, 0], hypot(r[2, 1], r[2, 2])), atan2(r[1, 0], r[0, 0])]


def check_start_range(gap, lateral, angle):
    close = gap < NEAR_START_GAP
    lateral_limit = NEAR_START_LATERAL if close else MAX_START_LATERAL
    angle_limit = NEAR_START_ANGLE if close else MAX_START_ANGLE
    distance = hypot(gap, lateral)
    failed = []
    if not -.004 < gap < MAX_REACH:
        failed.append(f"法向距离 {gap * 1000:.1f} mm（须大于 −4 mm、小于 {MAX_REACH * 1000:g} mm）")
    if lateral > lateral_limit:
        failed.append(f"横向偏差 {lateral * 1000:.1f} mm（上限 {lateral_limit * 1000:g} mm）")
    if angle > angle_limit:
        failed.append(f"腕部角度差 {degrees(angle):.1f}°（上限 {degrees(angle_limit):g}°）")
    if distance > MAX_REACH:
        failed.append(f"直线位移 {distance * 1000:.1f} mm（上限 {MAX_REACH * 1000:g} mm）")
    if failed:
        context = (f"法向距离低于 {NEAR_START_GAP * 1000:g} mm 时，使用近接触限制。" if close else "")
        raise StartRangeRejected("起点超出对位范围。" + "，".join(failed) + "。" + context)


def pose_between(start, goal, fraction):
    pose = start.copy()
    pose[:3, 3] += fraction * (goal[:3, 3] - start[:3, 3])
    pose[:3, :3] = cv2.Rodrigues(fraction * rotation_error(goal, start))[0] @ start[:3, :3]
    return pose


def smooth_progress(fraction):
    """Quintic time law with zero velocity and acceleration at both ends."""
    return fraction**3 * (10. + fraction * (-15. + 6. * fraction))


def ramp_progress(elapsed, duration, ramp):
    """Integrate a smoothstep velocity ramp, cruise, and a symmetric deceleration."""
    t = min(elapsed, duration - elapsed)
    if t < ramp:
        u = t / ramp
        distance = ramp * u**3 * (1. - .5 * u)
    else:
        distance = t - .5 * ramp
    fraction = distance / (duration - ramp)
    return fraction if elapsed <= duration / 2 else 1. - fraction


def joint_reference_step(goal, position, velocity, acceleration, dt, *, rate=JOINT_REFERENCE_RATE):
    """Exact step of a three-pole critically damped tracker for a held joint target."""
    error = position - goal
    linear = velocity + rate * error
    quadratic = .5 * (acceleration + 2 * rate * velocity + rate**2 * error)
    value = error + dt * (linear + dt * quadratic)
    slope = linear + 2 * dt * quadratic
    decay = exp(-rate * dt)
    return (goal + decay * value, decay * (slope - rate * value),
            decay * (2 * quadratic - 2 * rate * slope + rate**2 * value))


def fine_waypoints(start, target, normal):
    gap = (start[:3, 3] - target[:3, 3]) @ normal
    if gap <= NEAR_START_GAP:
        return (target,)
    hover = target.copy()
    hover[:3, 3] += normal * max(ALIGN_GAP, min(.085, gap))
    return hover, target


def suction_approach_end(start, target):
    travel = np.linalg.norm(target[:3, 3] - start[:3, 3])
    turn = np.linalg.norm(rotation_error(target, start))
    remaining = min(.002 / max(travel, 1e-9), radians(1) / max(turn, 1e-9), .5)
    return pose_between(start, target, 1. - remaining)


def preposition_candidates(start, target, normal, images, exact=None, *, coarse=False):
    tag = target @ np.linalg.inv(images.tag_to_pick)
    basis = tag[:3, :3]
    center = tag[:3, 3]
    h = images.calibration.size / 2
    corners = center + np.array([[-h, 0, h], [h, 0, h], [h, 0, -h], [-h, 0, -h]]) @ basis.T
    if (start[:3, 3] - target[:3, 3]) @ normal < .055:
        return []

    angle = np.linalg.norm(rotation_error(target, start))
    if angle > MAX_PREPOSITION_ANGLE + radians(12):
        return []
    # Keep up to 12° of the starting wrist orientation for the fine stage to remove.
    rotation_fraction = max(0., 1. - radians(12) / angle) if angle else 0.
    orientation = pose_between(start, target, rotation_fraction)[:3, :3]
    start_distance = np.linalg.norm(start[:3, 3] - target[:3, 3])
    depth_ceiling = .48
    if coarse:
        camera = start @ images.calibration.flange_camera
        observed_depth = (corners - camera[:3, 3]) @ camera[:3, 2]
        # Permit the already observed far edge while moving into the normal depth range.
        depth_ceiling = max(depth_ceiling, float(max(observed_depth)) + .003)
    proposals = [(exact, 0.)] if exact is not None else []
    if exact is None:
        gaps = COARSE_PREPOSITION_GAPS if coarse else PREPOSITION_GAPS
        for gap in gaps:
            for x, z in PREPOSITION_OFFSETS:
                goal = target.copy()
                goal[:3, :3] = orientation
                goal[:3, 3] += normal * gap + basis[:, 0] * x + basis[:, 2] * z
                penalty = .25 * hypot(x, z)
                proposals.append((goal, penalty))
                if radians(12.5) < angle <= MAX_START_ANGLE:
                    hold_wrist = goal.copy()
                    hold_wrist[:3, :3] = start[:3, :3]
                    proposals.append((hold_wrist, penalty + .005))
    candidates = []
    for goal, penalty in proposals:
        length = np.linalg.norm(goal[:3, 3] - start[:3, 3])
        gap, lateral, turn = Approach.errors(goal, target, normal)
        if (length > MAX_PREPOSITION_TRAVEL or gap < .060
                or np.linalg.norm(rotation_error(goal, start)) > MAX_PREPOSITION_ANGLE
                or hypot(gap, np.linalg.norm(lateral)) >= MAX_REACH
                or np.linalg.norm(lateral) > MAX_START_LATERAL or np.linalg.norm(turn) > MAX_START_ANGLE):
            continue
        if coarse and (gap < .180
                       or np.linalg.norm(goal[:3, 3] - target[:3, 3]) + MIN_COARSE_PROGRESS > start_distance):
            continue
        # Reject endpoints and interpolated wrist views that crop the tag.
        for fraction in np.linspace(0., 1., max(9, int(np.ceil(length / .020)) + 1)):
            camera = pose_between(start, goal, fraction) @ images.calibration.flange_camera
            points = (corners - camera[:3, 3]) @ camera[:3, :3]
            upper_depth = depth_ceiling if fraction < 1. else .48
            if np.any(points[:, 2] < .080) or np.any(points[:, 2] > upper_depth):
                break
            pixels = points @ images.intrinsics.T
            uv = pixels[:, :2] / pixels[:, 2:]
            margin = 4 if coarse and fraction < 1. else 9
            if (np.any(uv < margin) or np.any(uv > [WIDTH - 1 - margin, HEIGHT - 1 - margin])
                    or normal @ (camera[:3, 3] - center) < .45 * np.linalg.norm(camera[:3, 3] - center)):
                break
        else:
            candidates.append((length + penalty, goal))
    return [pose for _, pose in sorted(candidates, key=lambda item: item[0])]


class Approach:
    """Blend tangential correction and normal approach, with bounded increments."""

    def __init__(self):
        self.velocity = np.zeros(3)
        self.omega = np.zeros(3)

    @staticmethod
    def errors(actual, target, normal):
        delta = actual[:3, 3] - target[:3, 3]
        gap = float(delta @ normal)
        return gap, delta - gap * normal, rotation_error(target, actual)

    def step(self, actual, target, normal, dt, *, min_gap=0., board_velocity=None, board_omega=None,
             intercept_time=0.):
        gap, lateral, rotation = self.errors(actual, target, normal)
        slip, angle = np.linalg.norm(lateral), np.linalg.norm(rotation)
        # More position/orientation error requires more normal clearance.
        offset = max(min_gap, ALIGN_GAP * max(np.clip((slip - .003) / .020, 0, 1),
                                             np.clip((angle - radians(2)) / radians(8), 0, 1)))
        normal_speed = np.clip(3 * (offset - gap),
                               -(.004 + .021 * np.clip((gap - .012) / .045, 0, 1)), .012)
        desired = normal * normal_speed - 3.5 * lateral
        angular_speed = 3.5 * rotation
        if intercept_time:
            # The future point already includes board motion. Do not add feedforward twice.
            desired = normal * np.clip((offset - gap) / intercept_time, -.025, .012) - lateral / intercept_time
            angular_speed = rotation / intercept_time
        elif board_velocity is not None:
            desired += board_velocity
            angular_speed += board_omega
        desired = limited(desired, .025)
        angular_speed = limited(angular_speed, .14)
        # Filter only the motion request. Raw observations still drive all stop
        # and suction checks every servo tick.
        if board_velocity is not None:
            # Preserve response to a sustained sweep, damp small visual corrections more.
            gain = 1. - exp(-dt / (.055 if np.linalg.norm(board_velocity) > APPROACH_SPEED else .125))
            desired = self.velocity + gain * (desired - self.velocity)
            angular_speed = self.omega + gain * (angular_speed - self.omega)
        self.velocity += limited(desired - self.velocity, .10 * dt)
        self.omega += limited(angular_speed - self.omega, .65 * dt)
        command = actual.copy()
        # Lead compensates for the lag of the smooth joint reference.
        lead = .33
        advance, turn = self.velocity * lead, self.omega * lead
        if board_velocity is not None:
            # Use the fixed-board lookahead for approach and wrist correction.
            # A translating board needs more lead only along its measured sweep.
            tangent = board_velocity - normal * (board_velocity @ normal)
            direction = tangent / max(np.linalg.norm(tangent), 1e-9)
            sweep = direction * np.clip(advance @ direction, 0., np.linalg.norm(tangent) * lead)
            # Keep the smaller limit for near alignment. Farther out permit
            # two nominal steps, subject to the per-axis budget in Servo.send.
            lead_limit = MOVING_STEP * (1. + np.clip((gap - .020) / .040, 0., 1.))
            advance = sweep + limited(advance - sweep, lead_limit)
            turn = limited(turn, MOVING_TURN)
        command[:3, 3] += advance
        command[:3, :3] = cv2.Rodrigues(turn)[0] @ actual[:3, :3]
        return command, gap, float(slip), float(angle)


class Cancelled(Exception):
    pass


class StartRangeRejected(RuntimeError):
    pass


class PrepositionUnavailable(RuntimeError):
    pass


class CaptureWindowLost(RuntimeError):
    """The target moved during final visual verification, before any suction output was written."""


class RecheckFollowRoute(Exception):
    """A sustained lateral sweep is approaching the checked tracking boundary."""


class JointTargetRejected(RuntimeError):
    def __init__(self, message, joint=None, change=None):
        super().__init__(message)
        self.joint = joint
        self.change = change


class PathRejected(RuntimeError):
    def __init__(self, segment, code):
        self.code = code
        reason = "，控制柜判定路径经过奇异位形" if code == -24 else ""
        super().__init__(f"控制柜拒绝{segment}，路径检查返回 {code}{reason}。")


def six(result, label):
    vector = np.asarray(result, dtype=float)
    if vector.shape != (6,) or not np.isfinite(vector).all():
        raise RuntimeError(f"控制柜返回无效数据（{label}）。")
    return vector


class MovingJointPlan:
    """One checked IK goal spans at most two servo ticks. Never replay a sent point."""

    def __init__(self):
        self.goal = None
        self.pending = False
        self.scale = 1.
        self.solves = self.sends = 0

    def reusable(self, command, phase, stamp):
        return (self.pending and phase == self.phase and stamp >= self.stamp
                and 0 <= time() - self.stamp < MAX_FRAME_AGE - .010
                and monotonic() - self.planned_at < MOVING_PLAN_PERIOD
                and np.linalg.norm(command[:3, 3] - self.command[:3, 3]) < .6 * MOVING_STEP
                and np.linalg.norm(rotation_error(command, self.command)) < .6 * MOVING_TURN)

    def commit(self, goal, command, phase, stamp, scale, planned_at):
        self.goal, self.command, self.phase = goal, command, phase
        self.stamp, self.planned_at = stamp, planned_at
        self.pending = True
        # Keep a successful reduction instead of retrying the full lead every tick.
        self.scale = min(1., scale * 1.08)


class Servo:
    """Use the same continuous ServoJ/IK interface as the GitHub AUBO controller."""

    reference_rate = JOINT_REFERENCE_RATE

    def __init__(self, rpc, robot, cancelled, feedback_factory=None, sdk_factory=None, *, github=False):
        self.rpc, self.robot, self.cancelled = rpc, robot, cancelled
        self.feedback_factory, self.feedback = feedback_factory, None
        self.sdk_factory, self.sdk = sdk_factory, None
        self.github = github
        if github:
            self.reference_rate = GITHUB_JOINT_REFERENCE_RATE
        self.joint_speed_limit = JOINT_SPEED_LIMIT
        self.runtime = self.moving = False
        self.servo_api = None
        self.line_active = False
        self.joint_velocity = np.zeros(6)
        self.joint_acceleration = np.zeros(6)
        self.sent_velocity = np.zeros(6)
        self.sent_acceleration = np.zeros(6)

    def read(self, method, *args):
        group, name = method.split(".", 1)
        if self.sdk is not None and group == "MotionControl" and name in self.sdk.methods:
            return self.sdk.call(name, *args)
        if self.sdk is not None and group == "RuntimeMachine" and name in self.sdk.runtime_methods:
            return self.sdk.call_runtime(name)
        prefix = "" if method.startswith("RuntimeMachine.") else f"{self.robot}."
        return self.rpc(prefix + method, *args)

    def command(self, method, *args):
        code = self.read(method, *args)
        if type(code) is not int or code != 0:
            raise RuntimeError(f"{method} 返回 {code!r}。")

    def check(self, method, expected, *args):
        actual = self.read(method, *args)
        if type(actual) is not type(expected) or actual != expected:
            raise RuntimeError(f"{method} 当前为 {actual!r}，要求 {expected!r}。")

    def suction_states(self):
        return suction_output_states(self.read("IoControl.getStandardDigitalOutputs"))

    def healthy(self, active, read_only=False, *, holding=False):
        if active and self.feedback is not None:
            self.feedback.snapshot()
            return
        self.check("RobotState.getRobotModeType", "Running")
        self.check("RobotState.getSafetyModeType", "Normal")
        self.check("RobotState.isWithinSafetyLimits", True)
        self.check("RobotState.isCollisionOccurred", False)
        self.check("RuntimeMachine.getStatus", "Running" if active else "Stopped")
        mismatched = [] if read_only else [name for name, on in self.suction_states().items() if on != holding]
        if mismatched:
            detail = ("未开启，不能带载回位。" if holding else
                      "已开启，请先在示教器上确认工件已托稳并复位输出。")
            raise RuntimeError(f"{'、'.join(mismatched)} {detail}")

    def ready(self, offset, read_only=False, *, holding=False):
        self.healthy(False, read_only, holding=holding)
        self.check("RobotManage.isSimulationEnabled", False)
        self.check("RobotState.isSteady", True)
        self.check("RobotState.getActualTcpOffset", offset)
        self.check("MotionControl.getQueueSize", 0)
        self.check("MotionControl.getExecId", -1)
        if read_only:
            return
        self.check("RobotManage.getOperationalMode", "Manual")
        for index, name in SUCTION_OUTPUTS.items():
            assignment = self.read("IoControl.getStandardDigitalOutputRunstate", index)
            if assignment != "None":
                raise RuntimeError(f"{name} 当前的自动输出绑定为 {assignment!r}，要求为 None。")

    def path_result(self, a, b):
        if (np.linalg.norm(a[:3, 3] - b[:3, 3]) <= .001
                and np.linalg.norm(rotation_error(a, b)) <= .01):
            return 0
        result = self.read("RobotAlgorithm.validatePath1", 1, pose_values(a), 0., pose_values(b), 0., .004, True)
        if type(result) is not int:
            raise RuntimeError("控制柜返回了无效的路径检查结果。")
        return result

    def validate_path(self, a, b, segment="该段路线"):
        self.cancelled()
        result = self.path_result(a, b)
        if result != 0:
            raise PathRejected(segment, result)

    def check_fine_route(self, start, target, normal):
        points = fine_waypoints(start, target, normal)
        if len(points) == 1:
            self.validate_path(start, target, "靠近抓取点")
            return None
        hover, _ = points
        try:
            self.validate_path(start, hover, "移动到抓取悬停点")
            self.validate_path(hover, target, "从悬停点靠近抓取点")
            return None
        except PathRejected as original:
            if original.code != -24 or (start[:3, 3] - target[:3, 3]) @ normal < .055:
                raise
            # Some postures can reach the board only if the wrist turns later.
            for gap in ALTERNATE_HOVER_GAPS:
                for fraction in (.65, .35, 0.):
                    alternative = pose_between(start, target, fraction)
                    alternative[:3, 3] = target[:3, 3] + normal * gap
                    try:
                        self.validate_path(start, alternative, "移动到备选悬停点")
                        self.validate_path(alternative, target, "从备选悬停点靠近抓取点")
                    except PathRejected:
                        continue
                    return alternative
            raise original

    def parked_servo_api(self):
        try:
            self.check("MotionControl.getServoModeSelect", 0)
            return "select"
        except AuboRpcError as error:
            if error.code != -32601:
                raise
        try:
            self.check("MotionControl.isServoModeEnabled", False)
        except AuboRpcError as error:
            if error.code != -32601:
                raise
            return None
        return "legacy"

    def open_sdk(self):
        if self.sdk_factory is not None:
            self.cancelled()
            self.sdk = self.sdk_factory()

    def open(self, *, defer_servo=False):
        self.moving = False
        self.joint_velocity.fill(0.)
        self.joint_acceleration.fill(0.)
        self.sent_velocity.fill(0.)
        self.sent_acceleration.fill(0.)
        self.open_sdk()
        self.servo_api = self.parked_servo_api()
        self.minimum = six(self.read("RobotConfig.getLimitJointMinPositions"), "关节下限")
        self.maximum = six(self.read("RobotConfig.getLimitJointMaxPositions"), "关节上限")
        if self.github:
            limits = six(self.read("RobotConfig.getLimitJointMaxSpeeds"), "控制柜当前关节速度上限")
            if np.any(limits <= 0.):
                raise RuntimeError("控制柜返回无效的关节速度上限。")
            self.joint_speed_limit = np.minimum(limits, GITHUB_JOINT_SPEED_LIMIT)
        if self.feedback_factory is not None:
            self.feedback = self.feedback_factory()
        if self.feedback is None:
            self.reference = six(self.read("RobotState.getJointPositions"), "关节反馈")
        else:
            self.feedback.start()
            sample = self.feedback.wait_for_runtime("Stopped", self.cancelled)
            self.reference = sample.joints.copy()
        self.cancelled()
        self.request_runtime_start()
        if self.feedback is None:
            self.check("RuntimeMachine.getStatus", "Running")
        else:
            self.feedback.wait_for_runtime("Running", self.cancelled)
        if not defer_servo:
            self.enable_servo()

    def request_runtime_start(self):
        # Mark ownership before the RPC. A timeout can lose the reply after the command was accepted.
        self.runtime = True
        self.command("RuntimeMachine.start")

    def enable_servo(self):
        self.cancelled()
        if self.servo_api == "select":
            self.command("MotionControl.setServoModeSelect", 1)
            expires = monotonic() + .35
            while monotonic() < expires:
                self.cancelled()
                if self.read("MotionControl.getServoModeSelect") == 1:
                    return
                sleep(.007)
            raise RuntimeError("控制柜未确认进入官方模式 1（规划伺服）。")
        if self.servo_api == "legacy":
            self.command("MotionControl.setServoMode", True)
            self.check("MotionControl.isServoModeEnabled", True)

    def check_joint_limits(self, joints, label):
        excess = np.maximum(self.minimum - joints, joints - self.maximum)
        i = int(np.argmax(excess))
        if excess[i] > 0:
            bound = "下限" if joints[i] < self.minimum[i] else "上限"
            raise JointTargetRejected(f"J{i + 1} {label}超出控制柜关节{bound} {degrees(excess[i]):.2f}°。", i + 1)

    def inverse_step(self, reference, matrix):
        result = self.read("RobotAlgorithm.inverseKinematics", reference.tolist(), pose_values(matrix))
        if not isinstance(result, list) or len(result) != 2 or type(result[1]) is not int:
            raise RuntimeError("控制柜返回了无效的逆运动学结果。")
        if result[1] != 0:
            raise JointTargetRejected(f"控制柜无法求解当前末端步进的逆运动学，返回 {result[1]}。")
        goal = six(result[0], "逆运动学")
        # Express a wrapped solution on the current joint turn before applying real limits.
        goal = reference + (goal - reference + np.pi) % (2 * np.pi) - np.pi
        self.check_joint_limits(goal, "逆解")
        self.check_joint_change(reference, goal)
        return goal

    @staticmethod
    def check_joint_change(reference, goal):
        change = np.abs(goal - reference)
        i = int(np.argmax(change))
        if change[i] > IK_JOINT_CHANGE_LIMIT:
            raise JointTargetRejected(f"J{i + 1} 关节跳变 {degrees(change[i]):.2f}°，"
                                      f"单周期上限 {degrees(IK_JOINT_CHANGE_LIMIT):.2f}°。", i + 1, change[i])

    def check_github_joint_route(self, start, hover):
        self.check_joint_route(start, hover, "GitHub 悬停")

    def check_joint_route(self, start, hover, label, *, subdivisions=0):
        self.minimum = six(self.read("RobotConfig.getLimitJointMinPositions"), "关节下限")
        self.maximum = six(self.read("RobotConfig.getLimitJointMaxPositions"), "关节上限")
        joints = six(self.read("RobotState.getJointPositions"), "关节反馈")
        length = np.linalg.norm(hover[:3, 3] - start[:3, 3])
        turn = np.linalg.norm(rotation_error(hover, start))
        segments = max(1, int(np.ceil(max(length / (GITHUB_SPEED * GITHUB_LOOKAHEAD),
                                          turn / (GITHUB_ANGULAR_SPEED * GITHUB_LOOKAHEAD)))))
        def advance(seed, previous, fraction, remaining):
            self.cancelled()
            try:
                return self.inverse_step(seed, pose_between(start, hover, fraction))
            except JointTargetRejected as error:
                if remaining and error.change is not None and fraction > previous:
                    middle = (previous + fraction) * .5
                    halfway = advance(seed, previous, middle, remaining - 1)
                    return advance(halfway, middle, fraction, remaining - 1)
                raise JointTargetRejected(f"{label}路线在 {fraction:.0%} 处未通过关节连续性预检。{error}"
                                          " 请调整起点或减小腕部转角。", error.joint) from error

        for index in range(segments + 1):
            joints = advance(joints, max(0, index - 1) / segments, index / segments, subdivisions)

    def joint_step(self, goal):
        self.check_joint_change(self.reference, goal)
        reference, velocity, acceleration = joint_reference_step(goal, self.reference, self.joint_velocity,
                                                                 self.joint_acceleration, PERIOD,
                                                                 rate=self.reference_rate)
        return self.checked_reference(reference, velocity, acceleration)

    def checked_reference(self, reference, velocity, acceleration, *, period=PERIOD):
        if not np.isfinite(reference).all():
            raise JointTargetRejected("无效关节设定点。")
        self.check_joint_limits(reference, "伺服设定点")
        sent_velocity = (reference - self.reference) / period
        sent_acceleration = (sent_velocity - self.sent_velocity) / period
        jerk = (sent_acceleration - self.sent_acceleration) / period
        for values, limit, label in ((sent_velocity, self.joint_speed_limit, "速度"),
                                     (sent_acceleration, JOINT_ACCEL_LIMIT, "加速度"),
                                     (jerk, JOINT_JERK_LIMIT, "加加速度")):
            ratio = np.abs(values) / limit
            i = int(np.argmax(ratio))
            if ratio[i] > 1.:
                bound = float(np.broadcast_to(limit, values.shape)[i])
                unit = {"速度": "rad/s", "加速度": "rad/s²", "加加速度": "rad/s³"}[label]
                raise JointTargetRejected(
                    f"J{i + 1} 伺服设定点的{label}超限，{abs(values[i]):.4f} > {bound:g} {unit}。", i + 1)
        return reference, velocity, acceleration, sent_velocity, sent_acceleration

    def send(self, matrix, deadline, *, actual=None, plan=None, phase=None, stamp=None):
        if self.feedback is None:
            joints = six(self.read("RobotState.getJointPositions"), "关节反馈")
        else:
            joints = self.feedback.snapshot().joints
        error = np.abs(joints - self.reference)
        i = int(np.argmax(error))
        if error[i] > .035:
            raise RuntimeError(f"J{i + 1} 关节反馈偏离伺服指令，已中断。")
        rejection = None
        planned_at = monotonic()
        reuse = plan is not None and plan.reusable(matrix, phase, stamp)
        if reuse:
            deadline = min(deadline, planned_at + MAX_FRAME_AGE - (time() - plan.stamp))
        scale = plan.scale if plan is not None else 1.
        for attempt, fixed_scale in enumerate(IK_STEP_SCALES if actual is not None else (1.,)):
            self.cancelled()
            if monotonic() >= deadline:
                if rejection is not None:
                    raise JointTargetRejected(f"{rejection} 剩余伺服时间不足，已中断。") from rejection
                raise RuntimeError("逆解或本机调度超过伺服发送期限，已中断。")
            if plan is None:
                scale = fixed_scale
            pose = matrix if scale == 1. else pose_between(actual, matrix, scale)
            try:
                if reuse:
                    goal = plan.goal
                else:
                    if plan is not None:
                        plan.solves += 1
                    goal = self.inverse_step(self.reference, pose)
                # Interpolate between *checked* goals, then advance the joint
                # reference and recheck velocity, acceleration and jerk at 60 ms.
                blend = (plan is not None and not reuse and plan.goal is not None
                         and plan.phase == phase and not plan.pending and attempt == 0
                         and np.linalg.norm(matrix[:3, 3] - plan.command[:3, 3]) < 2 * MOVING_STEP
                         and np.linalg.norm(rotation_error(matrix, plan.command)) < 2 * MOVING_TURN
                         and np.max(np.abs(plan.goal - self.reference)) <= IK_JOINT_CHANGE_LIMIT)
                step_goal = (plan.goal + goal) * .5 if blend else goal
                reference, velocity, acceleration, sent_velocity, sent_acceleration = self.joint_step(step_goal)
            except JointTargetRejected as error:
                if rejection is None or error.joint is not None:
                    rejection = error
                if plan is not None:
                    # Re-solve a shorter Cartesian move, never clip a joint branch.
                    if not reuse:
                        factor = .4 if error.change is None else min(.5, .72 * IK_JOINT_CHANGE_LIMIT / error.change)
                        scale = max(.03125, scale * max(.125, factor))
                    reuse = False
            else:
                break
        else:
            if actual is not None:
                raise JointTargetRejected(f"{rejection} 缩小步进后仍无法安全执行，已中断。") from rejection
            raise rejection
        self.cancelled()
        if self.feedback is not None:
            self.feedback.snapshot()
        if monotonic() >= deadline:
            if rejection is not None:
                raise JointTargetRejected(f"{rejection} 缩步求解超过伺服发送期限，已中断。") from rejection
            raise RuntimeError("逆解或本机调度超过伺服发送期限，已中断。")
        self.moving = True
        self.last_send_at = monotonic()
        self.command("MotionControl.servoJoint", reference.tolist(), 0., 0., PERIOD, .08, 100.)
        self.reference, self.joint_velocity, self.joint_acceleration = reference, velocity, acceleration
        self.sent_velocity, self.sent_acceleration = sent_velocity, sent_acceleration
        if plan is not None:
            plan.sends += 1
            if reuse:
                plan.pending = False
            else:
                plan.commit(goal, matrix, phase, stamp, scale, planned_at)
        return scale

    def motion_is_quiet(self):
        if np.max(np.abs(self.sent_velocity)) > SETTLE_SPEED:
            return False
        speeds = (self.feedback.snapshot().joint_speeds if self.feedback is not None
                  else six(self.read("RobotState.getJointSpeeds"), "关节速度"))
        return np.max(np.abs(speeds)) <= SETTLE_SPEED

    def open_line(self, *, holding=False):
        self.open_sdk()
        self.parked_servo_api()
        radius = self.read("MotionControl.getEqradius")
        if type(radius) not in (int, float) or not np.isfinite(radius) or radius < 0:
            raise RuntimeError("控制柜返回无效的直线运动等效半径。")
        self.line_radius = radius
        self.feedback = self.feedback_factory(holding=True) if holding else self.feedback_factory()
        self.feedback.start()
        if not self.feedback.wait_for_runtime("Stopped", self.cancelled).line_idle:
            raise RuntimeError("开始直线运动前，控制柜尚未停稳或运动队列非空。")

    def start_line(self, goal, acceleration, velocity):
        self.cancelled()
        # A timeout may lose the acknowledgement after the controller accepted the line.
        self.line_active = True
        self.command("MotionControl.moveLine", pose_values(goal), acceleration, velocity, 0., 0.)

    def close(self):
        feedback, self.feedback = self.feedback, None
        if feedback is not None:
            feedback.stop()
        try:
            if self.line_active:
                self.stop_line()
            self.stop_runtime()
        finally:
            try:
                if feedback is not None:
                    feedback.close()
            finally:
                sdk, self.sdk = self.sdk, None
                if sdk is not None:
                    sdk.close()

    def stop_line(self):
        errors = []
        retry_stop = False
        try:
            self.command("MotionControl.stopLine", .08, .4)
        except (RuntimeError, OSError, ValueError, HTTPException) as error:
            errors.append(str(error))
            retry_stop = True
        try:
            deadline = monotonic() + 1.2
            while monotonic() < deadline:
                if (self.read("RobotState.isSteady") is True and self.read("MotionControl.getQueueSize") == 0
                        and self.read("MotionControl.getExecId") == -1):
                    self.line_active = False
                    return
                if retry_stop:
                    retry_stop = False
                    self.command("MotionControl.stopLine", .08, .4)
                sleep(.04)
        except (RuntimeError, OSError, ValueError, HTTPException) as error:
            errors.append(str(error))
        raise RuntimeError("直线运动停止未确认，请立即通过示教器或现场急停停机。 " + " / ".join(errors))

    def stop_runtime(self):
        if not self.runtime:
            return
        errors = []
        commands = []
        if self.moving:
            commands.append(("MotionControl.stopJoint", .8))
        if self.servo_api == "select":
            commands.append(("MotionControl.setServoModeSelect", 0))
        elif self.servo_api == "legacy":
            commands.append(("MotionControl.setServoMode", False))
        commands.append(("RuntimeMachine.stop",))
        for method, *args in commands:
            try:
                self.command(method, *args)
            except (RuntimeError, OSError, ValueError, HTTPException) as error:
                errors.append(str(error))
        self.runtime = False
        self.confirm_stopped(errors)

    def confirm_stopped(self, errors):
        try:
            deadline = monotonic() + 1.2
            while monotonic() < deadline:
                if (self.read("RuntimeMachine.getStatus") == "Stopped"
                        and self.read("RobotState.isSteady") is True
                        and self.read("MotionControl.getQueueSize") == 0
                        and self.read("MotionControl.getExecId") == -1
                        and self.servo_is_parked()):
                    return
                sleep(.04)
            errors.append("控制柜未同时确认运行时停止、机械臂停稳、运动队列为空及伺服退出。")
        except (RuntimeError, OSError, ValueError, HTTPException) as error:
            errors.append(str(error))
        raise RuntimeError("控制柜停机未完全确认，请立即查看示教器。 " + " / ".join(errors))

    def servo_is_parked(self):
        if self.servo_api == "select":
            return self.read("MotionControl.getServoModeSelect") == 0
        return self.servo_api != "legacy" or self.read("MotionControl.isServoModeEnabled") is False


class FollowOnlyServo(Servo):
    reference_rate = FOLLOW_REFERENCE_RATE
    translation_gain = 1.

    def extend_translation(self, actual, command, plan, gap, fresh):
        """Gradually add translational lead before IK, leaving wrist and joint limits intact."""
        room = 0.
        if fresh and plan.goal is not None and plan.scale >= 1.:
            used = float(np.max(np.abs(plan.goal - self.reference))) / IK_JOINT_CHANGE_LIMIT
            # Withdraw the extra lead as any joint approaches its checked step
            # budget or the tool moves inside the nominal hover clearance.
            joint_room = np.clip((.90 - used) / .25, 0., 1.)
            gap_room = np.clip((gap - .065) / (HoverIntercept.GAP - .065), 0., 1.)
            room = min(joint_room, gap_room)
        target_gain = 1. + (FOLLOW_TRANSLATION_GAIN - 1.) * room
        if target_gain < self.translation_gain:
            # Do not reuse or blend a longer cached goal after withdrawing lead.
            plan.goal, plan.pending = None, False
        self.translation_gain = min(self.translation_gain + .05, target_gain)
        if self.translation_gain <= 1.:
            return command
        result = command.copy()
        advance = command[:3, 3] - actual[:3, 3]
        result[:3, 3] = actual[:3, 3] + limited(advance * self.translation_gain, FOLLOW_MAX_LEAD)
        return result

    def read(self, method, *args):
        if method.startswith("IoControl.") and not method.startswith("IoControl.get"):
            raise RuntimeError("仅跟随模式禁止写入控制柜 IO。")
        return super().read(method, *args)


class MpcServo(FollowOnlyServo):
    """Use only the first optimized reference after a separate controller IK check."""

    mpc_mode = "mpc"

    def prepare(self):
        def fk(q):
            self.cancelled()
            result = self.read("RobotAlgorithm.forwardKinematics", q.tolist())
            if (not isinstance(result, list) or len(result) != 2
                    or type(result[1]) is not int or result[1] != 0):
                raise RuntimeError("控制柜未返回有效正解，不能启用 MPC。")
            return flange_transform(result[0])

        self.reference = six(self.read("RobotState.getJointPositions"), "关节反馈")
        self.minimum = six(self.read("RobotConfig.getLimitJointMinPositions"), "关节下限")
        self.maximum = six(self.read("RobotConfig.getLimitJointMaxPositions"), "关节上限")
        limits = six(self.read("RobotConfig.getLimitJointMaxSpeeds"), "关节速度上限")
        if np.any(limits <= 0.) or np.any(self.minimum >= self.maximum):
            raise RuntimeError("控制柜关节限制无效，不能启用 MPC。")
        self.joint_speed_limit = np.minimum(limits, JOINT_SPEED_LIMIT)
        self.check_joint_limits(self.reference, "MPC 起点")
        if np.any(self.minimum + .035 > self.reference) or np.any(self.maximum - .035 < self.reference):
            raise RuntimeError("起点接近关节限位，无法校验 MPC 运动学模型。")
        model = ArmModel(self.reference, fk)
        model.check(self.reference, flange_transform(self.read("RobotState.getToolPose")))
        self.controller = HoverMPC(model, PERIOD, self.minimum, self.maximum, self.joint_speed_limit,
                                   fast=self.mpc_mode in FAST_MODES)

    def optimize(self, moving, now):
        if self.feedback is not None:
            sample = self.feedback.snapshot()
            self.controller.model.check(sample.joints, sample.flange)
            if self.controller.dynamic is not None:
                self.controller.dynamic.feedback_age = max(0., monotonic() - sample.started)
                self.controller.dynamic.actual = sample.flange
        if self.controller.dynamic is not None:
            self.controller.dynamic.image_age = max(0., time() - moving.stamp)
        self.proposal = self.controller.solve(self.reference, self.sent_velocity, self.sent_acceleration,
                                             moving, now)
        return self.proposal

    def joint_step(self, goal):
        # The optimizer already constrains the discrete position differences.
        # Check them again, without putting another reference filter behind MPC.
        reference = self.proposal.joints
        self.check_joint_change(self.reference, reference)
        if np.max(np.abs(goal - reference)) > .0005:
            raise JointTargetRejected("MPC 首步与控制柜逆解不一致，已中断。")
        velocity = (reference - self.reference) / PERIOD
        acceleration = (velocity - self.sent_velocity) / PERIOD
        return self.checked_reference(reference, velocity, acceleration)


@dataclass(frozen=True)
class DualSpan:
    points: np.ndarray
    stamp: float
    targets: tuple
    metrics: dict
    floor: float = HoverIntercept.FLOOR


def check_span_age(span, now, remaining=0.):
    """A newer span cannot refresh the exposure used by an older setpoint."""
    age = now - span.stamp
    if not 0 <= age <= MAX_FRAME_AGE - remaining:
        sampled = span.metrics.get("sample_age_ms")
        detail = f"取图时 {sampled:.1f} ms，" if sampled is not None else ""
        raise RuntimeError(f"双频 MPC 轨迹关联图像已过期，停止发送。{detail}"
                           f"当前 {age*1000:.1f} ms，剩余发送时间 {remaining*1000:.0f} ms，"
                           f"上限 {MAX_FRAME_AGE*1000:.0f} ms。")


def wait_dual_tick(due, cancelled):
    """Wait on the original clock grid, polling cancellation between short sleeps."""
    # On the control PC Event.wait can wake a full OS tick late. Never shift
    # the next deadline to hide overruns, and never spin while holding the GIL.
    while True:
        cancelled()
        now = monotonic()
        if now >= due:
            return now
        sleep(min(DUAL_WAIT_SLICE, due - now))


class AdaptiveMpcServo(MpcServo):
    """One motion writer. The planning worker owns a separate IK connection."""

    pool = None
    stream = None
    stop_note = ""
    opening = False
    startup_note = ""
    STARTUP_QUERIES = frozenset((
        "MotionControl.getServoModeSelect", "MotionControl.isServoModeEnabled",
        "RobotConfig.getLimitJointMinPositions", "RobotConfig.getLimitJointMaxPositions",
        "RuntimeMachine.getStatus",
    ))

    def open_sdk(self):
        began = monotonic()
        try:
            super().open_sdk()
            if self.sdk is not None:
                self.sdk.set_timeout_ms(round(1000 * DUAL_START_TIMEOUT))
        except (RuntimeError, OSError) as error:
            raise RuntimeError(f"SDK 初始化失败，耗时 {(monotonic()-began)*1000:.0f} ms。{error}") from error

    def open(self, *, defer_servo=True):
        # Only the startup transport gets a longer timeout. Neither the live
        # feedback stream nor the independent planning RPC is modified.
        motion_rpc = self.rpc
        if hasattr(motion_rpc, "timeout"):
            self.rpc = copy(motion_rpc)
            self.rpc.timeout = DUAL_START_TIMEOUT
        self.opening = True
        self.startup_note = ""
        self.start_ack_lost = False
        try:
            super().open(defer_servo=True)
            self.cancelled()
            if self.start_ack_lost:
                # super().open has also waited for independent Running feedback.
                sample = self.feedback.snapshot()
                if not sample.line_idle or np.max(np.abs(sample.joint_speeds)) > SETTLE_SPEED:
                    raise RuntimeError("启动回执超时后未确认停稳和空队列，已中止。")
                self.startup_note += "启动回执超时，已独立确认运行时启动、关节停稳、队列为空，未重复启动。"
                LOG.warning("MPC RuntimeMachine.start verified by status and feedback; not replayed")
        finally:
            self.opening = False
            self.rpc = motion_rpc
            if self.sdk is not None:
                self.sdk.set_timeout_ms(round(1000 * MOTION_RPC_TIMEOUT))
        if not defer_servo:
            self.enable_servo()

    def request_runtime_start(self):
        if self.feedback is None:
            raise RuntimeError("双频 MPC 缺少独立反馈，禁止启动。")
        try:
            super().request_runtime_start()
        except TimeoutError as timeout:
            # Never retry the start write. A lost reply is not a rejection.
            self.cancelled()
            try:
                runtime = self.read("RuntimeMachine.getStatus")
            except (OSError, RuntimeError, HTTPException) as error:
                raise RuntimeError(f"{timeout} 无法确认运行时状态，未重发启动。{error}") from error
            if runtime != "Running":
                raise RuntimeError(f"{timeout} 运行时回读为 {runtime!r}，已中止，未重发启动。") from timeout
            self.start_ack_lost = True

    def read(self, method, *args):
        attempts = 2 if self.opening and method in self.STARTUP_QUERIES else 1
        for attempt in range(1, attempts + 1):
            if self.opening:
                self.cancelled()
            began = monotonic()
            try:
                if method == "MotionControl.servoJoint" and self.stream is not None:
                    return self.stream.call(f"{self.robot}.{method}", *args)
                result = super().read(method, *args)
            except TimeoutError as error:
                elapsed = (monotonic() - began) * 1000
                LOG.warning("MPC %s timeout after %.1f ms, attempt %d/%d", method, elapsed, attempt, attempts)
                if attempt == attempts:
                    raise TimeoutError(f"{method} 请求超时（第 {attempt} 次，耗时 {elapsed:.0f} ms）。") from error
                self.cancelled()
                sleep(.025)
                continue
            if attempt > 1:
                self.startup_note += f"{method} 首次超时，重读成功。"
                LOG.warning("MPC %s read recovered in %.1f ms", method, (monotonic()-began)*1000)
            elif self.opening and monotonic() - began > MOTION_RPC_TIMEOUT:
                LOG.warning("MPC slow startup call %s completed in %.1f ms", method, (monotonic()-began)*1000)
            return result

    def stop_snapshot(self):
        modern = self.servo_api == "select"
        methods = ["RuntimeMachine.getStatus", "RobotState.isSteady",
                   "MotionControl.getQueueSize", "MotionControl.getExecId"]
        if self.servo_api is not None:
            methods.append("MotionControl.getServoModeSelect" if modern else "MotionControl.isServoModeEnabled")
        if hasattr(self.rpc, "batch"):
            return self.rpc.batch([methods[0], *(f"{self.robot}.{m}" for m in methods[1:])])
        return [self.read(m) for m in methods]

    def confirm_stopped(self, errors):
        # Never repeat a write, even if its acknowledgement was lost. Require
        # all fields in the same fresh poll, never combine partial responses.
        expected = ["Stopped", True, 0, -1]
        if self.servo_api is not None:
            expected.append(0 if self.servo_api == "select" else False)
        deadline = monotonic() + 1.2
        last_error = None
        while monotonic() < deadline:
            try:
                values = self.stop_snapshot()
                if (monotonic() <= deadline and len(values) == len(expected)
                        and all(type(v) is type(e) and v == e for v, e in zip(values, expected))):
                    self.moving = False
                    self.stop_note = "已回读确认运行时停止、关节停稳、队列为空且无执行任务。"
                    if self.servo_api is not None:
                        self.stop_note += "已确认伺服退出。"
                    if errors or last_error:
                        LOG.warning("MPC stop verified after %s, read error=%s", errors, last_error)
                        self.stop_note = "停机通信出现异常，复核通过。" + self.stop_note
                    return
            except (RuntimeError, OSError, ValueError, HTTPException) as error:
                last_error = str(error) or type(error).__name__
            sleep(min(.04, max(0., deadline - monotonic())))
        if last_error:
            errors.append(last_error)
        raise RuntimeError("控制柜停机未完全确认，请立即查看示教器。 " + " / ".join(errors))

    def close(self):
        # Stop motion before waiting for any in-flight read-only IK call.
        try:
            super().close()
        finally:
            if self.stream is not None:
                self.stream.close()
                self.stream = None
            if self.pool is not None:
                self.pool.shutdown(wait=True, cancel_futures=True)
                self.pool = None

    def validate_point(self, q):
        self.check_joint_change(self.reference, q)
        _, _, _, v, a = self.checked_reference(q, None, None, period=SERVO_TICK)
        previous, _ = self.controller.model.at(self.reference)
        pose, _ = self.controller.model.at(q)
        travel, turn = HoverIntercept.errors(pose, previous)
        if (np.any(np.abs(v) > self.controller.speed + 5e-5)
                or np.max(np.abs(a)) > .442
                or np.max(np.abs(a - self.sent_acceleration)) > 6.03 * SERVO_TICK
                or travel > .025 * SERVO_TICK or turn > .14 * SERVO_TICK):
            raise JointTargetRejected("双频 MPC 插值速度、加速度或加加速度超限。")
        return pose, v, a

    def check_feedback_pose(self, state):
        self.controller.model.check(state.joints, state.flange)
        if np.max(np.abs(state.joints - self.reference)) > .035:
            raise RuntimeError("双频 MPC 关节反馈偏离上次指令。")

    def preview_point(self, span, index, check_pose):
        point = self.validate_point(span.points[index])
        sample = self.feedback.snapshot()
        self.check_feedback_pose(sample)
        check_pose(sample.flange, span.targets, span.floor)
        check_pose(point[0], span.targets, span.floor)
        return point, sample

    def send_point(self, q, due, spans, check_pose, *, woke=None, checked=None, remaining=0.):
        if woke is None:
            woke = monotonic()
        prepared = monotonic()
        if self.stream is not None:
            try:
                self.stream.prepare(max(0., due + .006 - prepared))
            except TimeoutError as error:
                raise RuntimeError(f"双频 MPC 建连未赶上发送期限，唤醒偏差 {(woke-due)*1000:.1f} ms，"
                                   f"等待建连 {(monotonic()-prepared)*1000:.1f} ms，已中断，不补发。") from error
        connected = monotonic()
        state = self.feedback.snapshot()
        # A new feedback sample or a newly available next span always gets
        # its own check. Reuse only immutable results for this exact point.
        if checked is None or checked[1] is not state:
            self.check_feedback_pose(state)
            check_pose(state.flange, spans[0].targets, spans[0].floor)
        if checked is None:
            pose, v, a = self.validate_point(q)
            check_pose(pose, spans[0].targets, spans[0].floor)
        else:
            (pose, v, a), _ = checked
        for newer in spans[1:]:
            check_pose(state.flange, newer.targets, newer.floor)
            check_pose(pose, newer.targets, newer.floor)
        self.cancelled()
        self.feedback.snapshot()
        now = time()
        for index, span in enumerate(spans):
            check_span_age(span, now, remaining if index == 0 else 0.)
        self.last_image_age_ms = round((now-spans[0].stamp)*1000, 1)
        tick = monotonic()
        interval = tick - self.last_send_at if self.moving else None
        if (tick > due + DUAL_TICK_TOLERANCE
                or (interval is not None and abs(interval - SERVO_TICK) > DUAL_TICK_TOLERANCE)):
            gap = f"间隔 {interval*1000:.1f} ms，" if interval is not None else ""
            reason = "调度超限" if tick > due + DUAL_TICK_TOLERANCE else "发送间隔超限"
            raise RuntimeError(f"双频 MPC {reason}，{gap}调度偏差 {(tick-due)*1000:.1f} ms，"
                               f"唤醒偏差 {(woke-due)*1000:.1f} ms，取规划 {(prepared-woke)*1000:.1f} ms，"
                               f"等待建连 {(connected-prepared)*1000:.1f} ms，校验 {(tick-connected)*1000:.1f} ms，"
                               "已中断，不补发。")
        self.moving, self.last_send_at = True, tick
        self.command("MotionControl.servoJoint", q.tolist(), 0., 0., SERVO_TICK, .08, 100.)
        self.ack_ms = (monotonic() - tick) * 1000
        self.reference, self.sent_velocity, self.sent_acceleration = q, v, a
        return tick


class HoverMetrics:
    def __init__(self, start, hover):
        self.origin = start[:3, 3]
        self.path = hover[:3, 3] - self.origin
        self.length_squared = self.path @ self.path
        self.previous = None
        self.speed = []
        self.sends = []

    def sample(self, state):
        position = state.flange[:3, 3]
        progress = (position - self.origin) @ self.path / self.length_squared
        if not .10 <= progress <= .90:
            return
        if self.previous is not None:
            stamp, prior = self.previous
            elapsed = state.started - stamp
            if elapsed < .9 * PERIOD:
                return
            self.speed.append(1000 * np.linalg.norm(position - prior) / elapsed)
        self.previous = state.started, position.copy()

    def summary(self, duration, frames, valid):
        return {
            "seconds": round(duration, 2),
            "speed_std_mm_s": round(float(np.std(self.speed)), 2) if len(self.speed) >= 3 else None,
            "valid_frames": valid,
            "frames": frames,
            "send_p95_ms": round(float(1000 * np.percentile(np.diff(self.sends), 95)), 1)
            if len(self.sends) >= 2 else None,
        }


@dataclass(frozen=True)
class GithubHandoff:
    start: np.ndarray
    target: np.ndarray
    normal: np.ndarray
    hover: np.ndarray


class PickSession:
    def __init__(self, preview, monitor, host, source_ip, robot, directory):
        self.preview, self.monitor = preview, monitor
        self.host, self.source_ip, self.robot = host, source_ip, robot
        self.directory = Path(directory)
        self.lock = Lock()
        self.stop = Event()
        self.worker = None
        self.active_mode = None
        self.status = {"phase": "idle"}
        self.planned_pose = None
        self.planned_mode = None
        self.planned_coarse = False
        self.github_handoff = None
        self.hover_plan = None
        self.hover_github_error = None
        self.hover_results = {}

    def state(self):
        with self.lock:
            return self.status_snapshot()

    def status_snapshot(self):
        state = {**self.status, "active": self.worker is not None}
        if self.worker is not None:
            state["control_mode"] = self.active_mode
        if self.github_handoff is not None:
            state["github_handoff_ready"] = True
        if self.hover_plan is not None:
            state.update(hover_ready=True, hover_results=dict(self.hover_results))
            if self.hover_github_error is not None:
                state["hover_github_error"] = self.hover_github_error
        return state

    def settings(self, fps, running):
        with self.lock:
            if self.worker is not None:
                raise ValueError("请先停止抓取，再更改相机设置。")
            previous_fps = self.preview.state()["fps"]
            state = self.preview.request(fps, running)
            if (self.hover_plan is not None or self.github_handoff is not None) and (fps != previous_fps or not running):
                self.hover_plan = None
                self.github_handoff = None
                self.hover_results.clear()
                self.status = {"phase": "idle"}
            return state

    def action(self, action, mode="tracking"):
        if mode not in ("github", "fixed", "moving", "tracking", *FOLLOW_MODES):
            raise ValueError("请选择有效的控制模式。")
        if mode in ("moving", *FOLLOW_MODES) and action not in ("start", "plan", "stop"):
            raise ValueError("移动板跟随需要先检查当前跟随起点。")
        if action == "stop":
            self.stop.set()
        with self.lock:
            if action in ("start", "plan", "preposition", "hover_plan", "hover_test"):
                if self.worker is not None:
                    raise ValueError("已有一轮抓取在运行。")
                if self.preview.state()["phase"] != "live" or self.monitor.state()["phase"] != "live":
                    raise ValueError("相机和控制柜都在线后才能开始。")
                if mode in MPC_MODES and action == "start" and (
                        self.status["phase"] != "mpc_ready" or self.status.get("control_mode") != mode):
                    raise ValueError("请先按当前速度档检查 MPC 路线。")
                if action == "preposition" and (self.status["phase"] != "planned" or self.planned_pose is None):
                    raise ValueError("请先检查预对位路线。")
                if action == "preposition" and self.planned_mode != mode:
                    raise ValueError("控制模式已切换，请用当前模式重新检查预对位路线。")
                if action == "hover_test" and (self.hover_plan is None or mode == "tracking"):
                    raise ValueError("请先检查悬停对照路线，并选择 MoveLine 或 GitHub 模式。")
                if action == "hover_test" and mode == "github" and self.hover_github_error is not None:
                    raise ValueError(self.hover_github_error)
                if action != "hover_test":
                    self.hover_plan = None
                    self.hover_results.clear()
                if action != "preposition":
                    self.planned_pose = None
                    self.planned_mode = None
                    self.planned_coarse = False
                if action in ("plan", "preposition", "hover_test") or (action == "start" and mode != "github"):
                    self.github_handoff = None
                self.stop.clear()
                self.status = {"phase": "waiting"}
                self.active_mode = mode
                self.worker = Thread(target=self.run, args=(action, mode), name="Visual pickup", daemon=True)
                self.worker.start()
            elif action == "stop":
                if self.worker is not None:
                    self.stop.set()
                    self.status["phase"] = "stopping"
            else:
                raise ValueError("请选择路线检查、预对位、悬停对照、开始抓取或停止。")
            return self.status_snapshot()

    def close(self):
        self.stop.set()
        with self.lock:
            worker = self.worker
        if worker is not None:
            worker.join()

    def publish(self, phase, **metrics):
        with self.lock:
            if not self.stop.is_set():
                self.status = {"phase": phase, **metrics}

    def cancelled(self):
        if self.stop.is_set():
            raise Cancelled()

    def motion_feedback(self, *, holding=False):
        return MotionFeedback(AuboRpc(self.host, self.source_ip, timeout=.095), self.robot, holding=holding)

    def run(self, action="start", mode="tracking"):
        driver = {**dict.fromkeys(DUAL_MODES, AdaptiveMpcServo), "mpc": MpcServo, "mpc_fast": MpcServo,
                  "intercept": FollowOnlyServo}.get(mode, Servo)
        servo = driver(AuboRpc(self.host, self.source_ip, timeout=MOTION_RPC_TIMEOUT), self.robot, self.cancelled, self.motion_feedback,
                       lambda: AuboSdkMotion.configured(self.host, self.robot), github=mode == "github")
        status = {"phase": "engaged"}
        try:
            if mode in MPC_MODES:
                servo.mpc_mode = mode
            if mode in FOLLOW_MODES:
                status = self.follow_intercept(servo, action)
            elif action == "start":
                if mode == "github":
                    self.pick_github(servo)
                elif mode == "moving":
                    self.pick_moving(servo)
                else:
                    self.pick(servo, fixed=mode == "fixed")
                if mode in ("fixed", "github"):
                    status["returned_to_start"] = True
            elif action == "hover_plan":
                status = self.plan_hover_comparison(servo)
            elif action == "hover_test":
                status = self.run_hover_comparison(servo, mode)
            elif mode == "moving":
                _, start, _, moving, waypoint = self.moving_start(servo, read_only=True)
                if waypoint is None:
                    note = "可直接进入精跟随。"
                else:
                    travel = np.linalg.norm(waypoint[:3, 3] - start[:3, 3])
                    note = f"先低速预对位约 {travel * 1000:.0f} mm，停稳复拍并复检后才进入精跟随。"
                status = {"phase": "moving_ready", "note": f"抓取点速度 {moving.speed * 1000:.1f} mm/s，"
                          f"板转速 {degrees(moving.turn_speed):.1f}°/s。{note}"
                          "首段关节连续性预检通过。精跟随通常每 120 ms 求解，伺服每 60 ms 发送。"}
            else:
                status = self.preposition(servo, execute=action == "preposition", fixed=mode != "tracking",
                                          github=mode == "github")
        except Cancelled:
            status = {"phase": "stopped"}
        except Exception as error:
            status = {"phase": "fault", "error": str(error), "control_mode": mode, "failed_stage": self.status["phase"]}
            if self.status["phase"] == "github_follow":
                for key in ("commands_sent", "actual_shift_mm", "actual_motion"):
                    status[key] = self.status[key]
            if mode in ("moving", *FOLLOW_MODES) and "ik_solves" in self.status:
                status["note"] = (f"本段上次反馈时已求逆解 {self.status['ik_solves']} 次，"
                                  f"伺服发送 {self.status['servo_sends']} 次。")
        finally:
            if mode in DUAL_MODES and servo.startup_note:
                status["note"] = servo.startup_note + status.get("note", "")
            if mode in DUAL_MODES and self.status.get("tick_ms") is not None:
                status["control_mode"] = mode
                status["note"] = (status.get("note", "") + " 上次统计的发送间隔均值 "
                                  f"{self.status['tick_ms']} ms，最大 {self.status['tick_max_ms']} ms。").strip()
            if mode in DUAL_MODES and self.status.get("ack_max_ms") is not None:
                status["note"] = status.get("note", "") + f"最近指令回执最大耗时 {self.status['ack_max_ms']} ms。"
            try:
                servo.close()
                if mode in DUAL_MODES and servo.stop_note:
                    status["note"] = (status.get("note", "") + " " + servo.stop_note).strip()
            except (RuntimeError, OSError, ValueError, HTTPException) as error:
                status = {**status, "phase": "fault", "error": f"{status.get('error', '')} {error}".strip()}
            with self.lock:
                self.status, self.worker = status, None

    def stable_observation(self, servo, images, timeout=12., *, after=None, allow_far=False):
        ends = monotonic() + timeout
        recent = deque()
        rejected = Counter()
        accepted = best_support = 0
        longest_window = OBSERVATION_WINDOW
        while monotonic() < ends:
            cycle = monotonic()
            self.cancelled()
            start_pose, observation = images.sample(servo)
            if observation is None:
                rejected[getattr(images, "last_issue", "未收到可用位姿")] += 1
            elif after is not None and observation[0] <= after:
                rejected["图像采集早于中继点停稳"] += 1
            else:
                stamp, pose, _, _ = observation
                if not recent or stamp > recent[-1][0]:
                    accepted += 1
                    recent.append(observation)
                    far = allow_far and np.linalg.norm(pose[:3, 3] - start_pose[:3, 3]) > MAX_REACH
                    window = FAR_OBSERVATION_WINDOW if far else OBSERVATION_WINDOW
                    longest_window = max(longest_window, window)
                    while stamp - recent[0][0] > window:
                        recent.popleft()
                    support = sum(np.linalg.norm(other[1][:3, 3] - pose[:3, 3]) < STABLE_POSITION_LIMIT
                                  and np.linalg.norm(rotation_error(other[1], pose)) < STABLE_ANGLE_LIMIT
                                  for other in recent)
                    best_support = max(best_support, support)
                    if support >= 4:
                        return start_pose, observation
            self.stop.wait(max(0., STABLE_OBSERVATION_PERIOD - (monotonic() - cycle)))
        if accepted:
            raise RuntimeError(f"检测到了 ID 0，但 {longest_window * 1000:g} ms 内最多 {best_support} 帧位姿一致，"
                               "需要至少 4 帧。请保持标签板与机械臂停稳。")
        reason = rejected.most_common(1)[0][0] if rejected else "未收到图像采样"
        raise RuntimeError(f"未取得有效的 ID 0 位姿。主要原因是{reason}。")

    def refresh_observation(self, servo, images, start_pose, anchor, *, allow_far=False):
        self.cancelled()
        servo.ready(images.calibration.tcp_offset)
        actual = flange_transform(servo.read("RobotState.getToolPose"))
        if (np.linalg.norm(actual[:3, 3] - start_pose[:3, 3]) > .002
                or np.linalg.norm(rotation_error(actual, start_pose)) > radians(1)):
            raise RuntimeError("预检期间机械臂位置变动。")
        flange, fresh = self.stable_observation(servo, images, timeout=3. if allow_far else .8, allow_far=allow_far)
        if (np.linalg.norm(flange[:3, 3] - start_pose[:3, 3]) > .002
                or np.linalg.norm(rotation_error(flange, start_pose)) > radians(1)):
            raise RuntimeError("预检期间机械臂位置变动。")
        if (np.linalg.norm(anchor[:3, 3] - fresh[1][:3, 3]) > .006
                or np.linalg.norm(rotation_error(anchor, fresh[1])) > radians(4)):
            raise RuntimeError("预检期间标签位置变动，请重新开始。")
        return fresh

    def plan_hover_comparison(self, servo):
        calibration = PickupCalibration(self.directory, self.host, self.robot)
        self.github_uncertainty(calibration)
        servo.ready(calibration.tcp_offset, read_only=True)
        images = PickObservations(self.preview, calibration)
        start, observation = self.stable_observation(servo, images)
        _, anchor, normal, _ = observation
        self.check_fine_start(start, anchor, normal)
        hover = self.github_hover(servo, start, anchor, normal)
        travel = np.linalg.norm(hover[:3, 3] - start[:3, 3])
        if travel < .010 or (start[:3, 3] - hover[:3, 3]) @ normal < 0.:
            raise RuntimeError("当前起点离悬停点太近或已在悬停点内侧，请用示教器略微退开后再检查。")
        if not preposition_candidates(start, anchor, normal, images, exact=hover):
            raise RuntimeError("悬停对照路线未通过标签入画检查，请调整示教器起点。")
        github_error = None
        try:
            servo.check_github_joint_route(start, hover)
        except JointTargetRejected as error:
            github_error = str(error)
        servo.check("RobotState.isSteady", True)
        actual = flange_transform(servo.read("RobotState.getToolPose"))
        if (np.linalg.norm(actual[:3, 3] - start[:3, 3]) > .002
                or np.linalg.norm(rotation_error(actual, start)) > radians(1)):
            raise RuntimeError("规划期间机械臂位姿改变，请重新检查悬停路线。")
        with self.lock:
            self.hover_plan = start, observation, hover
            self.hover_github_error = github_error
            self.hover_results.clear()
        return {"phase": "hover_ready", "note": f"同路线对照已检查，位移 {travel * 1000:.0f} mm。"
                "每轮使用同一起点、最高 15 mm/s，悬停即停。两轮之间用示教器恢复起点。"}

    def run_hover_comparison(self, servo, mode):
        if self.hover_plan is None or mode not in ("fixed", "github"):
            raise RuntimeError("请先检查悬停对照路线，并选择 MoveLine 或 GitHub 模式。")
        start, observation, hover = self.hover_plan
        _, anchor, normal, _ = observation
        calibration = PickupCalibration(self.directory, self.host, self.robot)
        images = PickObservations(self.preview, calibration)
        self.refresh_observation(servo, images, start, anchor)
        actual = flange_transform(servo.read("RobotState.getToolPose"))
        servo.validate_path(actual, hover, "复核悬停对照路线")
        if mode == "github":
            servo.check_github_joint_route(actual, hover)
        fresh = self.refresh_observation(servo, images, start, anchor)
        trial = HoverMetrics(start, hover)
        if mode == "fixed":
            servo.open_line()
        else:
            sigma = self.github_uncertainty(calibration)
            self.publish("github_servo_start")
            servo.open()
        frames_before, valid_before = self.preview.tag_counts()
        began = monotonic()
        if mode == "fixed":
            # Use the stored target and endpoint for both modes.
            self.follow_line(servo, start, hover, observation, min_gap=.035, trial=trial)
        else:
            self.follow_github(servo, images, start, hover, anchor, normal, fresh, sigma, trial=trial)
        duration = monotonic() - began
        frames, valid = self.preview.tag_counts()
        servo.close()
        with self.lock:
            self.hover_results[mode] = trial.summary(duration, frames - frames_before, valid - valid_before)
        return {"phase": "hover_done", "note": "悬停测试结束，已停稳。比较另一模式前请用示教器恢复同一起点。"}

    def pick(self, servo, *, fixed=False):
        calibration = PickupCalibration(self.directory, self.host, self.robot)
        servo.ready(calibration.tcp_offset)
        images = PickObservations(self.preview, calibration)
        start_pose, observation = self.stable_observation(servo, images, allow_far=fixed)
        return_points = [start_pose]
        _, anchor, normal, _ = observation
        try:
            self.check_fine_start(start_pose, anchor, normal)
            alternative = servo.check_fine_route(start_pose, anchor, normal)
        except (StartRangeRejected, PathRejected) as error:
            self.publish("planning")
            start_pose, observation = self.approach_preposition(
                servo, images, start_pose, observation, return_points, str(error), fixed=fixed)
            _, anchor, normal, _ = observation
            self.check_fine_start(start_pose, anchor, normal)
            alternative = servo.check_fine_route(start_pose, anchor, normal)
        fresh = self.refresh_observation(servo, images, start_pose, anchor)
        if fixed:
            points = fine_waypoints(start_pose, anchor, normal) if alternative is None else (alternative, anchor)
            servo.open_line()
            if len(points) > 1:
                self.follow_line(servo, start_pose, points[0], fresh, picking=True, min_gap=.015)
                self.publish("settling")
                servo.close()
                servo.ready(calibration.tcp_offset)
                start_pose, fresh = self.stable_observation(servo, images)
                if (np.linalg.norm(fresh[1][:3, 3] - anchor[:3, 3]) > .008
                        or np.linalg.norm(rotation_error(fresh[1], anchor)) > radians(4)):
                    raise RuntimeError("悬停后标签位置发生变化，已取消最后接近。")
                return_points.append(start_pose)
                servo.open_line()
            _, anchor, normal, _ = fresh
            self.check_fine_start(start_pose, anchor, normal)
            endpoint = suction_approach_end(start_pose, anchor)
            self.follow_line(servo, start_pose, endpoint, fresh, picking=True, speed=.004, min_gap=-.003)
            self.publish("settling")
            servo.close()
            self.engage_fixed(servo, images, anchor, normal)
            self.return_loaded(servo, calibration.tcp_offset, fresh, return_points)
            return
        observation = fresh
        if alternative is not None:
            servo.open()
            self.follow_segment(servo, images, start_pose, alternative, observation)
            servo.close()
            start_pose, observation = self.stable_observation(servo, images)
            _, anchor, normal, _ = observation
            self.check_fine_start(start_pose, anchor, normal)
            servo.validate_path(start_pose, anchor, "从备选悬停点靠近抓取点")
            observation = self.refresh_observation(servo, images, start_pose, anchor)
        servo.open()
        self.track(servo, images, start_pose, anchor, observation)
        self.engage(servo, images)

    def measure_moving(self, servo, images, *, after=None, timeout=5., guard=None):
        """Fit a contiguous stationary-camera window before starting a new segment."""
        limits = (.040, radians(14)) if isinstance(servo, MpcServo) and servo.mpc_mode in FAST_MODES else None
        moving = MovingBoard(follow_limits=limits)
        end = monotonic() + timeout
        failures = Counter()
        recent_poses = deque()
        usable = 0
        best_span = 0.
        limit_issue = None
        while monotonic() < end:
            self.cancelled()
            start, observation = images.sample(servo)
            if observation is None:
                failures[getattr(images, "last_issue", None) or "未收到新鲜的同步图像"] += 1
            elif after is not None and observation[0] <= after:
                failures["曝光早于复检开始"] += 1
            elif not 0 <= time() - observation[0] <= MAX_FRAME_AGE:
                failures["曝光时间异常或画面已过期"] += 1
            else:
                if guard is not None:
                    guard(start, observation)
                if moving.samples and observation[0] - moving.stamp > MAX_FRAME_AGE:
                    failures["相邻有效位姿间隔超过 160 ms"] += 1
                    moving = MovingBoard(follow_limits=limits)
                    recent_poses.clear()
                accepted = moving.update(observation)
                recent_poses.append((observation[0], accepted))
                while observation[0] - recent_poses[0][0] > OBSERVATION_WINDOW:
                    recent_poses.popleft()
                if not accepted:
                    failures["位姿跳变或重复帧"] += 1
                else:
                    usable += 1
                    best_span = max(best_span, moving.span)
                    if moving.ready and moving.span >= OBSERVATION_WINDOW:
                        # Two alternating pose branches can each look stationary
                        # once the tracker rejects every other observation.
                        if sum(ok for _, ok in recent_poses) < .70 * len(recent_poses):
                            failures["连续窗口内位姿跳变过多"] += 1
                        elif not (moving.position_error <= .007 and moving.angle_error <= radians(5)):
                            failures["位置或角度波动过大"] += 1
                        elif not 0 <= time() - moving.stamp <= MAX_FRAME_AGE:
                            failures["画面已过期"] += 1
                        else:
                            limit_issue = self.moving_speed_issue(moving, start, observation)
                            if not limit_issue:
                                return start, observation, moving
            self.stop.wait(STABLE_OBSERVATION_PERIOD)
        if limit_issue:
            raise RuntimeError(limit_issue)
        detail = "，".join(f"{reason} {count} 次" for reason, count in failures.most_common(3))
        raise RuntimeError(f"{timeout:g} 秒内采纳 {usable} 帧，最长连续拟合窗口 {best_span * 1000:.0f} ms"
                           f"（需至少 {OBSERVATION_WINDOW * 1000:g} ms）。{detail or '有效样本不足'}。")

    def check_moving_route(self, servo, start, target, normal):
        self.check_fine_start(start, target, normal)
        if servo.check_fine_route(start, target, normal) is not None:
            raise StartRangeRejected("当前腕部姿态需要备选悬停路线，无法直接精跟随。")

    def moving_start(self, servo, *, read_only=False, allow_waypoint=True, after=None):
        calibration = PickupCalibration(self.directory, self.host, self.robot)
        servo.ready(calibration.tcp_offset, read_only=read_only)
        images = PickObservations(self.preview, calibration, moving=True)
        start, observation, moving = self.measure_moving(servo, images, after=after)
        target, normal = moving.predict(time())
        waypoint = None
        far = np.linalg.norm(start[:3, 3] - target[:3, 3]) > MAX_REACH
        try:
            self.check_moving_route(servo, start, target, normal)
        except (StartRangeRejected, PathRejected) as issue:
            gap = float((start[:3, 3] - target[:3, 3]) @ normal)
            if isinstance(issue, PathRejected) and issue.code == -24 and gap < .055:
                raise PrepositionUnavailable(
                    f"{issue}当前法向间隙 {gap * 1000:.1f} mm，低于预对位要求的 55 mm。"
                    "已禁止近距离自动绕行。请调整机械臂起始构型、留出预对位空间后再检查路线。"
                ) from issue
            if not allow_waypoint or (isinstance(issue, PathRejected) and issue.code != -24):
                raise
            self.publish("moving_planning")
            candidates = preposition_candidates(start, target, normal, images, coarse=far)
            # Prefer a centered view with room for drift on either side of the fine workspace.
            preferred_gap = min(.190, (start[:3, 3] - target[:3, 3]) @ normal)

            def score(goal):
                gap, lateral, _ = Approach.errors(goal, target, normal)
                return np.linalg.norm(lateral) + abs(gap - preferred_gap)

            waypoint, _ = self.select_preposition(
                servo, start, target, normal, sorted(candidates, key=score), issue,
                lambda pose, board, axis: self.check_moving_route(servo, pose, board, axis))

        # Sample only the segment about to be executed. A waypoint is followed
        # by a new observation and a new joint check from the measured pose.
        servo.check_joint_route(start, target if waypoint is None else waypoint, "移动板", subdivisions=2)
        # Path RPCs can outlast a frame. Only refit while stationary, never bridge a gap mid-motion.
        if time() - observation[0] > MAX_FRAME_AGE / 2:
            _, observation, moving = self.measure_moving(servo, images, after=time())
            fresh, axis = moving.predict(time())
            self.check_tracking_displacement(fresh, target)
            changed = (np.linalg.norm(fresh[:3, 3] - target[:3, 3]) > .006
                       or np.linalg.norm(rotation_error(fresh, target)) > radians(4))
            if waypoint is None:
                self.check_fine_start(start, fresh, axis)
            elif not preposition_candidates(start, fresh, axis, images, exact=waypoint, coarse=far):
                raise RuntimeError("移动板已偏离预对位视野，请重新检查。")
            if changed:
                self.check_moving_route(servo, start if waypoint is None else waypoint, fresh, axis)
                if time() - observation[0] > MAX_FRAME_AGE:
                    raise RuntimeError("移动板路线复检用时超过视觉有效期，请重新检查。")
        servo.check("RobotState.isSteady", True)
        actual = flange_transform(servo.read("RobotState.getToolPose"))
        if (np.linalg.norm(actual[:3, 3] - start[:3, 3]) > .002
                or np.linalg.norm(rotation_error(actual, start)) > radians(1)):
            raise RuntimeError("预检期间机械臂姿态改变，请重新检查跟随起点。")
        return images, start, observation, moving, waypoint

    @staticmethod
    def moving_speed_issue(moving, actual, observation):
        _, target, normal, _ = observation
        gap = float((actual[:3, 3] - target[:3, 3]) @ normal)
        speed_limit, turn_limit = moving.speed_limits(gap)
        normal_speed = abs(float(moving.velocity @ normal))
        violations = []
        if moving.speed > speed_limit:
            violations.append(f"抓取点移动过快 {1000 * moving.speed:.1f} > {speed_limit * 1000:g} mm/s")
        if normal_speed > APPROACH_SPEED:
            violations.append(f"法向移动过快 {1000 * normal_speed:.1f} > {APPROACH_SPEED * 1000:g} mm/s")
        if moving.turn_speed > turn_limit:
            violations.append(f"板转动过快 {degrees(moving.turn_speed):.1f} > {degrees(turn_limit):g}°/s")
        if violations:
            return "，".join(violations) + f"。当前法向间隙 {gap * 1000:.1f} mm。"
        return None

    @staticmethod
    def moving_metrics(moving, actual, observation):
        _, target, normal, _ = observation
        gap = float((actual[:3, 3] - target[:3, 3]) @ normal)
        speed_limit, turn_limit = moving.speed_limits(gap)
        return {"target_speed_mm_s": round(moving.speed * 1000, 1),
                "target_turn_deg_s": round(degrees(moving.turn_speed), 1),
                "speed_limit_mm_s": round(speed_limit * 1000), "turn_limit_deg_s": round(degrees(turn_limit)),
                "follow_only": bool(moving.follow_only)}

    @staticmethod
    def check_hover_gap(pose, target, normal, floor=HoverIntercept.FLOOR):
        gap = float((pose[:3, 3] - target[:3, 3]) @ normal)
        if not gap >= floor:
            raise RuntimeError(f"法向间隙要求至少 {floor*1000:g} mm，当前或预计为 {gap * 1000:.1f} mm。")

    def follow_intercept(self, servo, action):
        """All follow modes use hover-only drivers, with no transfer to suction control."""
        if action not in ("plan", "start"):
            raise ValueError("仅跟随模式只支持检查路线、开始和停止。")
        calibration = PickupCalibration(self.directory, self.host, self.robot)
        # Even a dry run checks that both valves are off and have no automatic binding.
        servo.ready(calibration.tcp_offset)
        mpc = isinstance(servo, MpcServo)
        dual = isinstance(servo, AdaptiveMpcServo)
        mode = servo.mpc_mode if mpc else "intercept"
        phase_prefix = "mpc" if mpc else "intercept"
        if mpc:
            self.publish("mpc_model")
            servo.prepare()
        images = PickObservations(self.preview, calibration, moving=True, follow_only=True)
        start, observation, moving = self.measure_moving(servo, images)
        anchor, axis = moving.predict(time())
        self.check_hover_gap(start, observation[1], observation[2])
        zone = None
        if mode in ZONE_MODES:
            zone = servo.controller.zone = HoverZone(images.tag_to_pick, calibration.size)
            zone.check_clearance(observation[1], start, observation[2])
            if mode in DYNAMIC_MODES:
                servo.controller.dynamic = DynamicSpeed(start)

        def hover_goal(board, normal):
            return HoverIntercept.hover(zone.project(board, start) if zone else board, normal)

        def check_route(board, normal):
            self.check_hover_gap(start, board, normal)
            goal = hover_goal(board, normal)
            if zone:
                for f in np.linspace(0., 1., 11):
                    zone.check_clearance(board, pose_between(start, goal, f), normal)
            length, angle = HoverIntercept.errors(start, goal)
            if length > MAX_REACH or angle > MAX_START_ANGLE:
                raise StartRangeRejected(f"到悬停点需移动 {length * 1000:.1f} mm、转动 {degrees(angle):.1f}°，"
                                         "仅跟随首段上限为 240 mm、25°。")
            if not preposition_candidates(start, board, normal, images, exact=goal):
                raise StartRangeRejected("到 80 mm 悬停点的预计视野或深度不合适，请让标签完整入画并调整起点。")
            servo.validate_path(start, goal, "仅跟随悬停路线")
            servo.check_joint_route(start, goal, "仅跟随悬停", subdivisions=2)
            return goal, length

        def review_route(checked, length, board, normal):
            self.check_tracking_displacement(board, anchor)
            self.check_hover_gap(start, board, normal)
            shift, turn = HoverIntercept.errors(checked, hover_goal(board, normal))
            if (shift > .006 or turn > radians(4)
                    or not preposition_candidates(start, board, normal, images, exact=checked)):
                return check_route(board, normal)
            return checked, length

        hover, travel = check_route(anchor, axis)
        if time() - observation[0] > MAX_FRAME_AGE / 2:
            _, observation, moving = self.measure_moving(servo, images, after=time())
        fresh, normal = moving.predict(time())
        self.check_hover_gap(start, observation[1], observation[2])
        hover, travel = review_route(hover, travel, fresh, normal)
        servo.check("RobotState.isSteady", True)
        actual = flange_transform(servo.read("RobotState.getToolPose"))
        drift, rotation = HoverIntercept.errors(actual, start)
        if drift > .002 or rotation > radians(1) or not 0 <= time() - observation[0] <= MAX_FRAME_AGE:
            raise RuntimeError("跟随预检期间起点变化或图像过期，请重新检查。")
        note = ""
        if mpc:
            if dual and servo.parked_servo_api() is None:
                raise RuntimeError("双频模式要求控制柜支持可确认的 ServoJ 模式。")
            step = servo.optimize(AdaptiveForecast().update(moving) if dual else moving,
                                  time() + (PERIOD if dual else 0.))
            self.check_hover_gap(step.pose, observation[1], observation[2])
            self.check_hover_gap(step.pose, fresh, normal)
            if zone:
                zone.check_clearance(observation[1], step.pose, observation[2])
                zone.check_clearance(fresh, step.pose, normal)
            servo.joint_step(servo.inverse_step(servo.reference, step.pose))
            if dual:
                trial = copy(servo)
                for q in JointSpline(servo.reference).span(step.joints):
                    pose, v, a = trial.validate_point(q)
                    self.check_hover_gap(pose, observation[1], observation[2])
                    self.check_hover_gap(pose, fresh, normal)
                    if zone:
                        zone.check_clearance(observation[1], pose, observation[2])
                        zone.check_clearance(fresh, pose, normal)
                    trial.reference, trial.sent_velocity, trial.sent_acceleration = q, v, a
            if not 0 <= time() - observation[0] <= MAX_FRAME_AGE:
                raise RuntimeError("MPC 预检时画面已过期，请重新检查。")
            note = f"MPC 首步试算 {step.milliseconds:.1f} ms，正逆解校验通过。"
            if dual:
                note += f"首段 {SUBSTEPS} 个插值点检查通过，实机发送周期尚待验证。"
            if zone:
                note += "区域档按居中 60 mm 标签、200 mm 方板检查，仅悬停。"
            if mode == "mpc_dynamic":
                note += "本次按动态速度档独立预检。"
            if mode == "mpc_rolling":
                note += "连续滚动档仅更新标定板参考，法兰相对起点仍限 240 mm / 25°。"
        if action == "plan":
            return {"phase": phase_prefix + "_ready", "control_mode": mode,
                    **(zone.metrics(fresh, actual) if zone else {}),
                    **(servo.controller.dynamic.metrics if mode in DYNAMIC_MODES else {}),
                    "note": note + f"当前间隙 {1000 * Approach.errors(actual, fresh, normal)[0]:.1f} mm，"
                            f"初始悬停路线约 {travel * 1000:.1f} mm，板速 {moving.speed * 1000:.1f} mm/s。"
                            + "启动时重新测量并检查，不执行吸取。"}

        self.cancelled()
        if mpc:
            self.publish("mpc_runtime" if dual else "mpc_opening")
        if dual:
            servo.open(defer_servo=True)
        else:
            servo.open()
        if mpc:
            # Startup can outlast a vision deadline. Only before the first
            # setpoint, rebuild the fit from exposures after servo readiness.
            ready_at = time()
            self.publish("mpc_reacquire", note=servo.startup_note if dual else "")

            def guard_start(actual, sample):
                self.check_hover_gap(actual, sample[1], sample[2])
                self.check_tracking_displacement(sample[1], anchor)
                drift, rotation = HoverIntercept.errors(actual, start)
                if drift > .002 or rotation > radians(1):
                    raise RuntimeError("MPC 启动期间机械臂起点变化，请重新检查路线。")

            actual, observation, moving = self.measure_moving(
                servo, images, after=ready_at, timeout=1.5, guard=guard_start)
            self.cancelled()
            fresh, normal = moving.predict(time())
            self.check_hover_gap(actual, fresh, normal)
            review_route(hover, travel, fresh, normal)
            if not servo.motion_is_quiet():
                raise RuntimeError("MPC 启动复测时关节未停稳，已中止。")
            if not 0 <= time() - observation[0] <= MAX_FRAME_AGE:
                raise RuntimeError("MPC 启动复测图像已过期，请重新检查路线。")
            self.publish("mpc_first_step")
            if dual:
                return self.follow_dual(servo, images, start, anchor, observation, moving)
        planner, approach, plan = HoverIntercept(), Approach(), MovingJointPlan()
        deadline = next_health = monotonic()
        ends = deadline + 38.
        while monotonic() < ends:
            self.cancelled()
            cycle = monotonic()
            if cycle > deadline + .022:
                raise RuntimeError("伺服循环调度中断。")
            actual, update = images.sample(servo)
            if update is not None:
                # A close reading must stop motion even when rejected as a pose outlier.
                self.check_hover_gap(actual, update[1], update[2])
                self.check_tracking_displacement(update[1], anchor, "相机观测")
            observation, accepted = self.moving_update(moving, observation, update, actual)
            stamp, raw, normal, depth = observation
            now = time()
            if not 0 <= now - stamp <= MAX_FRAME_AGE:
                raise RuntimeError("标签丢失、遮挡或画面过期，跟随已中断。")
            if servo.feedback is None and cycle >= next_health:
                servo.healthy(True)
                next_health = cycle + .25
            current, axis = moving.predict(now)
            offset, turn = self.check_tracking_displacement(current, anchor, "当前估计")
            self.check_hover_gap(actual, raw, normal)
            self.check_hover_gap(actual, current, axis)
            gap, lateral, _ = Approach.errors(actual, raw, normal)
            if mpc:
                step = servo.optimize(moving, now)
                command, horizon = step.pose, servo.controller.horizon
                phase = "mpc_follow"
            else:
                target, direction, horizon = planner.aim(
                    moving, actual, now, anchor,
                    lambda pose, n, goal: preposition_candidates(actual, pose, n, images, exact=goal))
                velocity = moving.velocity + np.cross(moving.omega, axis * HoverIntercept.GAP)
                command, *_ = approach.step(actual, target, direction, PERIOD, min_gap=HoverIntercept.GAP,
                                            board_velocity=velocity, board_omega=moving.omega, intercept_time=horizon)
                estimated_gap = float((actual[:3, 3] - current[:3, 3]) @ axis)
                command = servo.extend_translation(actual, command, plan, min(gap, estimated_gap),
                                                   accepted and now - stamp <= PERIOD)
                phase = "intercept_track" if planner.tracking else ("intercept_aim" if horizon else "intercept_align")
            for pose in (actual, command):
                if np.linalg.norm(pose[:3, 3] - start[:3, 3]) > MAX_REACH:
                    raise RuntimeError("已到本轮 240 mm 跟随范围边界。")
            self.check_hover_gap(command, raw, normal)
            self.check_hover_gap(command, current, axis)
            if plan.goal is not None:
                self.check_hover_gap(plan.command, raw, normal)
                self.check_hover_gap(plan.command, current, axis)
            deadline = cycle + PERIOD
            send_by = min(deadline - .010, monotonic() + MAX_FRAME_AGE - (time() - stamp))
            metrics = self.moving_metrics(moving, actual, observation)
            if mpc:
                # No replay or shortened IK retry: this tick has exactly one checked solution.
                servo.send(command, send_by)
                plan.solves += 1
                plan.sends += 1
                metrics.update(mpc_ms=round(step.milliseconds, 2), mpc_iterations=step.iterations,
                               target_offset_mm=round(offset * 1000, 1), target_angle_deg=round(degrees(turn), 1))
            else:
                servo.send(command, send_by, actual=actual, plan=plan, phase=(phase, accepted), stamp=stamp)
            metrics.update(follow_only=True, horizon_ms=round(horizon * 1000), ik_solves=plan.solves,
                           servo_sends=plan.sends, gap_mm=round(gap * 1000, 1),
                           lateral_mm=round(float(np.linalg.norm(lateral)) * 1000, 1),
                           depth_mm=round(depth * 1000, 1), age_ms=round((now - stamp) * 1000))
            self.publish(phase, **metrics)
            self.stop.wait(max(0., deadline - monotonic()))
        self.cancelled()
        return {"phase": phase_prefix + "_done", "control_mode": mode}

    def follow_dual(self, servo, images, start, anchor, observation, moving):
        """Plan one span ahead. Never queue a second span or replay a stale point."""
        if servo.feedback is None or servo.servo_api is None:
            raise RuntimeError("双频 MPC 需要独立的控制柜状态反馈和伺服模式确认。")
        # Keep the original worker as the sole ServoJ writer. The copied
        # reference advances in 60 ms knots, separately from 30 ms setpoints.
        planner = copy(servo)
        planner.rpc = AuboRpc(self.host, self.source_ip, timeout=.045)
        planner.sdk = None
        planner.controller.warm = None
        forecast = AdaptiveForecast()
        spline = JointSpline(servo.reference)
        zone = planner.controller.zone
        dynamic = planner.controller.dynamic
        continuous = servo.mpc_mode == "mpc_rolling"
        rolling = RollingAnchor(anchor, zone, continuous=continuous) if zone else None

        def guard_target(target, source):
            if rolling:
                if continuous:
                    return rolling.guard(target, source)
                rolling.guard(target)
            return self.check_tracking_displacement(target, rolling.local if rolling else anchor, source)

        def check_pose(pose, targets, floor=HoverIntercept.FLOOR):
            if np.linalg.norm(pose[:3, 3] - start[:3, 3]) > MAX_REACH:
                raise RuntimeError("已到本轮 240 mm 跟随范围边界。")
            if zone and np.linalg.norm(rotation_error(pose, start)) > MAX_START_ANGLE:
                raise RuntimeError("区域档法兰相对本轮起点转角超过 25°。")
            for target, normal in targets:
                self.check_hover_gap(pose, target, normal, floor)
                if zone:
                    zone.check_clearance(target, pose, normal, floor)

        def plan_span(next_due=None):
            nonlocal observation
            floor = HoverIntercept.FLOOR
            def guard_sample(actual, update):
                check_pose(actual, ((update[1], update[2]),), floor)
                guard_target(update[1], "相机观测")

            actual, observation, accepted, waited = self.sample_dual_span(
                images, planner, moving, observation, guard_sample, next_due,
                dynamic is not None)
            stamp, raw, normal, depth = observation
            now = time()
            sample_age = (now-stamp)*1000
            transient = None
            if dynamic is not None:
                dynamic.ack = getattr(servo, "ack_ms", 0.) / 1000
                transient = dynamic.admit(moving, actual, normal, now, accepted and servo.moving, zone)
                issue = self.moving_speed_issue(moving, actual, observation)
                if issue:
                    raise RuntimeError(issue)
                if transient is not None:
                    predicted, direction = transient
                    guard_target(predicted, "短时追赶预测")
                    where = HoverIntercept.hover(zone.project(predicted, actual), direction)
                    check_pose(where, (transient,))
                    if not preposition_candidates(actual, predicted, direction, images, exact=where):
                        raise RuntimeError("短时追赶预测视野或深度不合适，已中断。")
            current, axis = moving.predict(now)
            offset, turn = guard_target(current, "当前估计")
            filtered = forecast.update(moving)
            # Account for the spline's one-knot delay within the estimator's
            # 100 ms extrapolation bound. Never advance the exposure stamp.
            estimate = filtered.forecast(now + PERIOD, PERIOD)
            guard_target(estimate[0], "自适应估计")
            targets = ((raw, normal), (current, axis), estimate)
            if transient is not None:
                targets += (transient,)
            check_pose(actual, targets, floor)
            if zone:
                selected = HoverIntercept.hover(zone.project(current, actual), axis)
                check_pose(selected, targets, floor)
                if not preposition_candidates(actual, current, axis, images, exact=selected):
                    raise RuntimeError("区域档预计悬停视野、深度或姿态不合适，停止跟随。")
            step = planner.optimize(filtered, now + PERIOD)
            check_pose(step.pose, targets, floor)
            self.cancelled()
            goal = planner.inverse_step(planner.reference, step.pose)
            knot, _, _, v, a = planner.joint_step(goal)
            points = spline.span(knot)
            planner.reference, planner.sent_velocity, planner.sent_acceleration = knot, v, a
            gap, lateral, _ = Approach.errors(actual, raw, normal)
            metrics = self.moving_metrics(moving, actual, observation)
            if dynamic is not None:
                metrics.update(dynamic.metrics)
            if rolling:
                rolling.advance(current, actual, axis, moving, accepted)
                # Relative to the initial board pose for display only. Never rebase
                # the flange check or DynamicSpeed's braking reference.
                total, total_angle = HoverIntercept.errors(rolling.initial, current)
                offset, turn = HoverIntercept.errors(rolling.local, current)
                if continuous:
                    shift, tilt = HoverIntercept.errors(start, actual)
                    metrics.update(flange_room_mm=round(float(MAX_REACH-shift)*1000, 1),
                                   flange_room_deg=round(degrees(MAX_START_ANGLE-tilt), 1))
                metrics.update(zone.metrics(current, actual), zone_rolls=rolling.count,
                               zone_total_mm=round(float(total)*1000, 1),
                               zone_total_deg=round(degrees(total_angle), 1))
            metrics.update(sample_age_ms=round(sample_age, 1), refresh_ms=round(waited*1000, 1),
                           follow_only=True, mpc_ms=round(step.milliseconds, 2),
                           mpc_iterations=step.iterations, horizon_ms=round(planner.controller.horizon*1000),
                           target_offset_mm=round(offset*1000, 1), target_angle_deg=round(degrees(turn), 1),
                           gap_mm=round(gap*1000, 1), lateral_mm=round(float(np.linalg.norm(lateral))*1000, 1),
                           depth_mm=round(depth*1000, 1), linear_weight=round(forecast.weights[0]*100),
                           turn_weight=round(forecast.weights[1]*100))
            return DualSpan(points, stamp, targets, metrics, floor)

        servo.pool = ThreadPoolExecutor(max_workers=1, thread_name_prefix="Hover planner")
        servo.pool.submit(lambda: None)  # Warm the worker outside the send loop.
        if servo.sdk is None and hasattr(servo.rpc, "preconnect"):
            servo.stream = servo.rpc.preconnect()
        span = plan_span()
        if not servo.motion_is_quiet():
            raise RuntimeError("双频 MPC 首段发送前关节未停稳。")
        if servo.stream is not None:
            try:
                servo.stream.wait_ready(MOTION_RPC_TIMEOUT)
            except TimeoutError as error:
                raise RuntimeError("双频 MPC 首次 TCP 建连超时，未使能伺服。") from error
        self.cancelled()
        check_span_age(span, time(), PERIOD-SERVO_TICK)
        self.publish("mpc_enabling")
        servo.enable_servo()
        self.publish("mpc_first_send")
        due = monotonic()
        end = due + 38.
        pending = None
        sent = planned = 0
        intervals = deque(maxlen=50)
        acks = deque(maxlen=50)
        last = None
        while due < end:
            index = sent % SUBSTEPS
            checked = preview = None
            if zone and sent:
                # Only the writer mutates the prior sent reference. Preview
                # one point early, never send early or skip the live snapshot.
                wait_dual_tick(due - .006, self.cancelled)
                if index:
                    preview = span
                elif pending is not None and pending.done():
                    preview = pending.result()
                if preview is not None:
                    checked = servo.preview_point(preview, index, check_pose)
            woke = wait_dual_tick(due, self.cancelled)
            if woke >= end:
                break
            if index == 0:
                if pending is not None:
                    if not pending.done():
                        raise RuntimeError("双频 MPC 下一段未按时就绪，停止发送。")
                    span, pending = pending.result(), None
                planned += 1
            # A completed plan may already contain a fault or a closer board.
            # Use it as an additional guard, never as a replacement mid-span.
            guards = (span, pending.result()) if pending is not None and pending.done() else (span,)
            tick = servo.send_point(span.points[index], due, guards, check_pose, woke=woke,
                                    checked=checked if span is preview else None,
                                    remaining=max(0., due+(SUBSTEPS-1-index)*SERVO_TICK-monotonic()))
            acks.append(servo.ack_ms)
            sent += 1
            if index == 0:
                pending = servo.pool.submit(lambda next_due=due+PERIOD: plan_span(next_due))
            if last is not None:
                intervals.append((tick-last)*1000)
            last = tick
            if index == SUBSTEPS-1 or sent == 1:
                self.publish("mpc_dual_follow", **span.metrics, ik_solves=planned, servo_sends=sent,
                             age_ms=servo.last_image_age_ms,
                             ack_ms=round(sum(acks)/len(acks), 2), ack_max_ms=round(max(acks), 2),
                             connect_ms=round(servo.stream.connect_ms, 2) if servo.stream else None,
                             tick_ms=round(sum(intervals)/len(intervals), 2) if intervals else None,
                             tick_max_ms=round(max(intervals), 2) if intervals else None)
            due += SERVO_TICK
        self.cancelled()
        return {"phase": "mpc_done", "control_mode": servo.mpc_mode,
                "note": f"双频 MPC 已执行 {planned} 段规划、{sent} 条关节指令。"}

    def sample_dual_span(self, images, planner, moving, previous, guard, next_due, dynamic):
        """Wait only on the planner thread. Budget to the last send, not the first."""
        began = monotonic()
        cutoff = began + DUAL_REFRESH_LIMIT
        if next_due is not None:
            cutoff = min(cutoff, next_due - DUAL_PLAN_RESERVE)
        observation = previous
        accepted = False
        refresh_start = None
        while True:
            self.cancelled()
            actual, update = images.sample(planner)
            if update is not None:
                guard(actual, update)
            observation, used = self.moving_update(moving, observation, update, actual,
                                                    defer_speed=dynamic)
            if update is not None and not used:
                # Rejected jumps cannot refresh the exposure clock.
                accepted = False
            else:
                accepted |= used
            now = monotonic()
            age = time() - observation[0]
            if not 0 <= age <= MAX_FRAME_AGE:
                raise RuntimeError("双频 MPC 标签丢失或图像过期。")
            lead = max(0., next_due-now) if next_due is not None else DUAL_PLAN_RESERVE
            remaining = lead + (SUBSTEPS-1)*SERVO_TICK
            issue = getattr(images, "last_issue", None)
            if accepted and age+remaining <= MAX_FRAME_AGE-DUAL_TICK_TOLERANCE:
                break
            if now >= cutoff or (update is not None and not used):
                break
            if refresh_start is None:
                refresh_start = now
            sleep(min(.002, cutoff-now))
        if age+remaining > MAX_FRAME_AGE:
            detail = issue or ("标签位姿未采纳" if not accepted else "没有更近的同步帧")
            raise RuntimeError(f"双频 MPC 轨迹关联图像预计在末点过期，停止发送。"
                               f"当前 {age*1000:.1f} ms，距末点 {remaining*1000:.1f} ms，"
                               f"上限 {MAX_FRAME_AGE*1000:.0f} ms。{detail}。")
        return actual, observation, accepted, now-refresh_start if refresh_start is not None else 0.

    def pick_moving(self, servo):
        images, start, observation, moving, waypoint = self.moving_start(servo)
        if waypoint is not None:
            first_target = observation[1]
            servo.open()
            self.follow_segment(servo, images, start, waypoint, observation, moving=moving)
            servo.close()
            self.publish("moving_reacquire")
            images, start, observation, moving, _ = self.moving_start(servo, allow_waypoint=False, after=time())
            self.check_tracking_displacement(observation[1], first_target)
        anchor = observation[1]
        initial_normal = observation[2]
        finish_at = monotonic() + 38.
        for attempt in range(2):
            self.check_tracking_displacement(observation[1], anchor)
            if monotonic() >= finish_at:
                raise RuntimeError("本轮未在限定时间内达到抓取条件。")
            servo.open()
            try:
                self.track(servo, images, start, anchor, observation, moving=moving, finish_at=finish_at,
                           allow_recheck=attempt == 0)
            except RecheckFollowRoute:
                servo.close()
                self.publish("moving_route_recheck")
                recheck_end = min(finish_at, monotonic() + 1.)
                images, actual, observation, moving, _ = self.moving_start(
                    servo, allow_waypoint=False, after=time())
                self.check_tracking_displacement(observation[1], anchor)
                fresh_gap = (actual[:3, 3] - observation[1][:3, 3]) @ observation[2]
                if monotonic() >= recheck_end or fresh_gap < FAST_FOLLOW_GAP:
                    raise RuntimeError("横向跟随复检超时或剩余间隙不足，已停稳。")
                # Only renew lateral displacement after a fresh controller check.
                # Retain the original normal, wrist and total robot travel bounds.
                anchor = anchor.copy()
                delta = observation[1][:3, 3] - anchor[:3, 3]
                anchor[:3, 3] += delta - initial_normal * (delta @ initial_normal)
                servo.open()
                self.track(servo, images, start, anchor, observation, moving=moving, finish_at=finish_at)
            try:
                self.engage(servo, images, moving=moving)
                return
            except CaptureWindowLost:
                if attempt:
                    raise
                self.publish("moving_recheck")
                images, _, observation, moving, _ = self.moving_start(servo, allow_waypoint=False)

    @staticmethod
    def check_tracking_displacement(target, anchor, source="目标位姿"):
        offset = float(np.linalg.norm(target[:3, 3] - anchor[:3, 3]))
        turn = float(np.linalg.norm(rotation_error(target, anchor)))
        if not (offset <= .045 and turn <= radians(14)):
            raise RuntimeError(f"目标超出了本轮对位范围。{source}相对本轮起点的位移 "
                               f"{offset * 1000:.2f} / 45 mm，转角 {degrees(turn):.2f} / 14°。"
                               "请重新检查目标位置和路线。")
        return offset, turn

    @staticmethod
    def github_uncertainty(calibration):
        rms = calibration.position_rms_mm
        if type(rms) not in (int, float) or not np.isfinite(rms) or not 0 < rms < 12.5:
            raise RuntimeError("GitHub 同步需要有效的手眼留出误差，且位置 RMS 小于 12.5 mm。")
        return max(rms / 1000, STABLE_POSITION_LIMIT)

    @staticmethod
    def github_hover(servo, start, target, normal, *, approach_only=False, check_joints=False):
        tool_axis = target[:3, :3].T @ -normal
        last_path_error = last_joint_error = None
        for gap in (.080, .070, .060):
            for turn in (1., .65, .35, 0.):
                hover = pose_between(start, target, turn)
                hover[:3, 3] = target[:3, 3] + normal * gap
                if approach_only and (start[:3, 3] - hover[:3, 3]) @ normal < -.002:
                    continue
                if (hover[:3, :3] @ tool_axis) @ -normal <= np.cos(radians(7)):
                    continue
                try:
                    servo.validate_path(start, hover, "GitHub 跟随至悬停点")
                    servo.validate_path(hover, suction_approach_end(hover, target), "从悬停点到吸取位")
                    if check_joints:
                        servo.check_github_joint_route(start, hover)
                except PathRejected as error:
                    last_path_error = error
                except JointTargetRejected as error:
                    last_joint_error = error
                else:
                    return hover
        if last_joint_error or last_path_error:
            raise last_joint_error or last_path_error
        if approach_only:
            raise StartRangeRejected("当前起点前方没有满足 GitHub 同步姿态的悬停点。")
        raise RuntimeError("找不到满足 GitHub 同步角度的悬停点。")

    def check_github_entry(self, start, target, normal, sigma):
        self.check_fine_start(start, target, normal)
        distance = np.linalg.norm(start[:3, 3] - target[:3, 3])
        if not GithubFollow.can_enter_fine(distance, sigma):
            raise StartRangeRejected(f"GitHub 精跟随接管距离 {distance * 1000:.1f} mm，"
                                     f"需要进入 {FINE_ENTRY_DISTANCE * 1000:g} mm 范围。")

    def github_route(self, servo, start, target, normal, sigma, *, check_joints=False):
        self.check_github_entry(start, target, normal, sigma)
        return self.github_hover(servo, start, target, normal, approach_only=True, check_joints=check_joints)

    def make_github_handoff(self, servo, start, observation, sigma):
        _, target, normal, _ = observation
        hover = self.github_route(servo, start, target, normal, sigma, check_joints=True)
        return GithubHandoff(start, target, normal, hover)

    def pick_github(self, servo):
        calibration = PickupCalibration(self.directory, self.host, self.robot)
        sigma = self.github_uncertainty(calibration)
        servo.ready(calibration.tcp_offset)
        images = PickObservations(self.preview, calibration)
        if self.github_handoff is None:
            start, observation = self.stable_observation(servo, images, allow_far=True)
            return_points = [start]
            try:
                handoff = self.make_github_handoff(servo, start, observation, sigma)
            except (StartRangeRejected, PathRejected) as error:
                self.publish("planning")
                start, observation = self.approach_preposition(
                    servo, images, start, observation, return_points, str(error), fixed=True, sigma=sigma)
                handoff = self.make_github_handoff(servo, start, observation, sigma)
        else:
            handoff = self.github_handoff
            self.publish("github_handoff_check")
            self.refresh_observation(servo, images, handoff.start, handoff.target)
            actual = flange_transform(servo.read("RobotState.getToolPose"))
            return_points = [actual]
            self.check_github_entry(actual, handoff.target, handoff.normal, sigma)
            servo.validate_path(actual, handoff.hover, "复核已确认的 GitHub 悬停路线")
            servo.check_github_joint_route(actual, handoff.hover)
            handoff = GithubHandoff(actual, handoff.target, handoff.normal, handoff.hover)
        start, anchor, normal, hover = handoff.start, handoff.target, handoff.normal, handoff.hover
        fresh = self.refresh_observation(servo, images, start, anchor)
        self.publish("github_servo_start")
        servo.open()
        self.github_handoff = None
        self.follow_github(servo, images, start, hover, anchor, normal, fresh, sigma)
        servo.close()

        actual, observation = self.stable_observation(servo, images)
        return_points.append(actual)
        _, target, normal, _ = observation
        if (np.linalg.norm(target[:3, 3] - anchor[:3, 3]) > .008
                or np.linalg.norm(rotation_error(target, anchor)) > radians(4)):
            raise RuntimeError("GitHub 同步后标签移位，取消最后接近。")
        self.check_fine_start(actual, target, normal)
        endpoint = suction_approach_end(actual, target)
        servo.validate_path(actual, endpoint, "GitHub 同步后的 MoveLine 精抓")
        self.refresh_observation(servo, images, actual, target)
        servo.open_line()
        self.follow_line(servo, actual, endpoint, observation, picking=True, speed=.004, min_gap=-.003)
        self.publish("settling")
        servo.close()
        self.engage_fixed(servo, images, target, normal)
        self.return_loaded(servo, calibration.tcp_offset, observation, return_points)

    def follow_github(self, servo, images, start, hover, anchor, normal, observation, sigma, *, trial=None):
        core = GithubFollow(float((hover[:3, 3] - anchor[:3, 3]) @ normal))
        tool_axis = anchor[:3, :3].T @ -normal
        path = hover[:3, 3] - start[:3, 3]
        length2 = path @ path
        previous = start[:3, 3].copy()
        velocity = np.zeros(3)
        stationary = np.zeros(3)
        initial_gap = (start[:3, 3] - anchor[:3, 3]) @ normal
        deadline = monotonic()
        ends = deadline + max(24., 4 * sqrt(length2) / GITHUB_SPEED + 10.)
        quiet_since = None
        commands_sent = 0
        actual_motion = False
        while monotonic() < ends:
            self.cancelled()
            cycle = monotonic()
            if cycle > deadline + .022:
                raise RuntimeError("GitHub 跟随控制周期超过发送期限。")
            actual, update = images.sample(servo)
            if update:
                observation = update
            stamp, measured_target, _, depth = observation
            age = time() - stamp
            if not 0 <= age <= MAX_FRAME_AGE:
                raise RuntimeError("GitHub 跟随的视觉反馈已过期。")
            if (np.linalg.norm(measured_target[:3, 3] - anchor[:3, 3]) > .012
                    or np.linalg.norm(rotation_error(measured_target, anchor)) > radians(6)):
                raise RuntimeError("固定板位置改变，已停止 GitHub 跟随。")
            if servo.feedback is None:
                servo.healthy(True)
            if trial is not None:
                trial.sample(servo.feedback.snapshot())
            position = actual[:3, 3]
            velocity += .4 * ((position - previous) / PERIOD - velocity)
            previous = position.copy()
            alignment = float(np.clip((actual[:3, :3] @ tool_axis) @ -normal, -1., 1.))
            goal = core.step(anchor[:3, 3], stationary, normal, sigma, position, velocity, alignment, PERIOD)
            lead = (goal - position) * (GITHUB_LOOKAHEAD / .02 if core.follow else 1.)
            command = actual.copy()
            command[:3, 3] += limited(lead, GITHUB_SPEED * GITHUB_LOOKAHEAD)
            progress = 1.
            for point in (position, command[:3, 3]):
                progress = np.clip((point - start[:3, 3]) @ path / max(length2, 1e-12), 0., 1.)
                if (np.linalg.norm(point - start[:3, 3] - progress * path) > .010
                        or (point - anchor[:3, 3]) @ normal < min(.035, initial_gap - .004)):
                    raise RuntimeError("GitHub 跟随偏离通过检查的悬停路线。")
            remaining = np.linalg.norm(position - hover[:3, 3])
            orientation = pose_between(start, hover, 1. if remaining < .003 else progress)
            angular_step = limited(rotation_error(orientation, actual), GITHUB_ANGULAR_SPEED * GITHUB_LOOKAHEAD)
            command[:3, :3] = cv2.Rodrigues(angular_step)[0] @ actual[:3, :3]
            turn = rotation_error(hover, actual)
            actual_shift = np.linalg.norm(position - start[:3, 3])
            actual_motion = (actual_motion or actual_shift > .0005
                             or np.linalg.norm(rotation_error(actual, start)) > radians(.25))
            if core.ready and remaining < .003 and np.linalg.norm(turn) < radians(2):
                if servo.motion_is_quiet():
                    quiet_since = cycle if quiet_since is None else quiet_since
                    if cycle - quiet_since >= SETTLE_TIME:
                        return
                else:
                    quiet_since = None
            else:
                quiet_since = None
            deadline = cycle + PERIOD
            servo.send(command, min(deadline - .010, monotonic() + (MAX_FRAME_AGE - (time() - stamp))),
                       actual=actual)
            commands_sent += 1
            self.publish("github_follow", gap_mm=round(remaining * 1000, 1),
                         lateral_mm=round(core.tangent * 1000, 1), depth_mm=round(depth * 1000, 1),
                         age_ms=round(age * 1000), github_phase=core.phase, commands_sent=commands_sent,
                         actual_shift_mm=round(actual_shift * 1000, 1), actual_motion=bool(actual_motion))
            if trial is not None:
                trial.sends.append(servo.last_send_at)
            self.stop.wait(max(0., deadline - monotonic()))
        raise RuntimeError("GitHub 跟随未在限定时间内到达同步悬停状态。")

    @staticmethod
    def check_fine_start(start, anchor, normal):
        gap, lateral, angle = Approach.errors(start, anchor, normal)
        check_start_range(gap, np.linalg.norm(lateral), np.linalg.norm(angle))

    @staticmethod
    def select_preposition(servo, start, anchor, normal, candidates, initial_issue=None, check_route=None,
                           *, coarse=False):
        rejected = set()
        check_route = servo.check_fine_route if check_route is None else check_route
        label = "中继观察位" if coarse else "预对位点"
        for candidate in candidates:
            try:
                servo.validate_path(start, candidate, f"移动到{label}")
                alternative = None if coarse else check_route(candidate, anchor, normal)
            except (StartRangeRejected, PathRejected, JointTargetRejected) as error:
                rejected.add(str(error))
            else:
                return candidate, alternative
        details = "".join(sorted(rejected))
        raise PrepositionUnavailable(f"{initial_issue or ''}未找到能保持标签入画且通过检查的{label}路线。"
                                     f"{details}请调整机械臂起始构型并保持标签完整入画后再规划。")

    def find_preposition_stage(self, servo, images, start, observation, initial_issue, sigma, *, allow_coarse):
        _, anchor, normal, _ = observation
        candidates = [] if initial_issue else [start]
        candidates += preposition_candidates(start, anchor, normal, images)
        check_route = (lambda pose, target, direction: self.github_route(
            servo, pose, target, direction, sigma, check_joints=pose is start)) if sigma is not None else None
        try:
            candidate, hover = self.select_preposition(servo, start, anchor, normal, candidates,
                                                       initial_issue, check_route)
        except PrepositionUnavailable:
            if not allow_coarse:
                raise
            candidates = preposition_candidates(start, anchor, normal, images, coarse=True)
            if not candidates:
                raise
            candidate, _ = self.select_preposition(servo, start, anchor, normal, candidates, initial_issue,
                                                   coarse=True)
            return candidate, None, True
        return candidate, hover, False

    def reach_preposition(self, servo, images, start, candidate, observation, fixed, *, coarse=False):
        anchor = observation[1]
        far = fixed and np.linalg.norm(anchor[:3, 3] - start[:3, 3]) > MAX_REACH
        fresh = self.refresh_observation(servo, images, start, anchor, allow_far=far)
        if fixed:
            servo.open_line()
            self.follow_line(servo, start, candidate, fresh, speed=PREPOSITION_SPEED, coarse=coarse)
        else:
            servo.open()
            self.follow_segment(servo, images, start, candidate, fresh)
        arrived_at = time() if coarse else None
        servo.close()
        servo.ready(images.calibration.tcp_offset)
        if coarse:
            self.publish("coarse_rechecking")
        actual, latest = self.stable_observation(servo, images, after=arrived_at)
        target = latest[1]
        if (np.linalg.norm(target[:3, 3] - anchor[:3, 3]) > .015
                or np.linalg.norm(rotation_error(target, anchor)) > radians(8)):
            raise RuntimeError("预对位期间目标位置或角度变动，已中止。")
        return actual, latest

    def approach_preposition(self, servo, images, start, observation, return_points, initial_issue, *, fixed,
                             sigma=None):
        candidate, _, coarse = self.find_preposition_stage(servo, images, start, observation, initial_issue, sigma,
                                                           allow_coarse=fixed)
        if coarse:
            start, observation = self.reach_preposition(servo, images, start, candidate, observation, fixed=True,
                                                        coarse=True)
            return_points.append(start)
            self.publish("planning")
            try:
                self.check_fine_start(start, observation[1], observation[2])
            except StartRangeRejected as error:
                initial_issue = str(error)
            else:
                initial_issue = None
            candidate, _, _ = self.find_preposition_stage(servo, images, start, observation, initial_issue, sigma,
                                                          allow_coarse=False)
        if candidate is not start:
            start, observation = self.reach_preposition(servo, images, start, candidate, observation, fixed)
            return_points.append(start)
        return start, observation

    def plan_preposition(self, servo, images, start, observation, fixed, sigma, *, after_coarse=False):
        _, anchor, normal, _ = observation
        self.publish("planning")
        github = sigma is not None
        try:
            if github:
                self.check_github_entry(start, anchor, normal, sigma)
            else:
                self.check_fine_start(start, anchor, normal)
        except StartRangeRejected as error:
            initial_issue = str(error)
        else:
            initial_issue = None
        candidate, alternate_hover, coarse = self.find_preposition_stage(
            servo, images, start, observation, initial_issue, sigma, allow_coarse=fixed and not after_coarse)
        self.cancelled()
        servo.check("RobotState.isSteady", True)
        actual = flange_transform(servo.read("RobotState.getToolPose"))
        if (np.linalg.norm(actual[:3, 3] - start[:3, 3]) > .002
                or np.linalg.norm(rotation_error(actual, start)) > radians(1)):
            raise RuntimeError("规划期间机械臂位姿改变，请重新规划。")
        prefix = "已到中继观察位，停稳并复拍。" if after_coarse else ""
        if candidate is start:
            note = "当前起点已通过精抓范围和路径检查。"
            if github:
                self.github_handoff = GithubHandoff(start, anchor, normal, alternate_hover)
                note = "当前起点已进入 GitHub 精跟随范围，已保存通过关节连续性检查的悬停路线。"
            elif alternate_hover is not None:
                note += ("静态精抓会执行备选路线，到位后复核。" if fixed
                         else "精抓会先经备选悬停点，再用新画面复核。")
            return {"phase": "prepositioned", "note": prefix + note}
        travel = np.linalg.norm(candidate[:3, 3] - start[:3, 3])
        rotation = np.linalg.norm(rotation_error(candidate, start))
        xyz = " / ".join(f"{mm:.1f}" for mm in candidate[:3, 3] * 1000)
        label = "中继观察位" if coarse else "预对位点"
        note = f"{label} TCP（基座 XYZ）{xyz} mm，移动 {travel * 1000:.0f} mm，转向 {degrees(rotation):.1f}°。"
        if coarse:
            note += "到位后停稳复拍，再检查精抓起点。"
        self.planned_pose = start, anchor, candidate
        self.planned_mode = "github" if github else "fixed" if fixed else "tracking"
        self.planned_coarse = coarse
        result = {"phase": "planned", "note": prefix + note, "planned_mode": self.planned_mode}
        if coarse:
            result["coarse_stage"] = True
        return result

    def preposition(self, servo, *, execute, fixed=False, github=False):
        planned, coarse = self.planned_pose, self.planned_coarse
        self.planned_pose = None
        self.planned_mode = None
        self.planned_coarse = False
        self.github_handoff = None
        calibration = PickupCalibration(self.directory, self.host, self.robot)
        sigma = self.github_uncertainty(calibration) if github else None
        servo.ready(calibration.tcp_offset, read_only=not execute)
        images = PickObservations(self.preview, calibration)
        start, observation = self.stable_observation(servo, images, allow_far=fixed)
        if not execute:
            return self.plan_preposition(servo, images, start, observation, fixed, sigma)

        self.publish("planning")
        if planned is None:
            raise RuntimeError("当前没有经过检查的预对位点。")
        planned_start, planned_anchor, candidate = planned
        _, anchor, normal, _ = observation
        if (np.linalg.norm(start[:3, 3] - planned_start[:3, 3]) > .002
                or np.linalg.norm(rotation_error(start, planned_start)) > radians(1)
                or np.linalg.norm(anchor[:3, 3] - planned_anchor[:3, 3]) > .008
                or np.linalg.norm(rotation_error(anchor, planned_anchor)) > radians(4)):
            raise RuntimeError("机械臂或工件已偏离规划时的位姿，请重新检查预对位。")
        eligible = preposition_candidates(start, anchor, normal, images, exact=candidate, coarse=coarse)
        check_route = (lambda pose, target, direction: self.github_route(
            servo, pose, target, direction, sigma)) if github else None
        self.select_preposition(servo, start, anchor, normal, eligible, check_route=check_route, coarse=coarse)
        actual, latest = self.reach_preposition(servo, images, start, candidate, observation, fixed, coarse=coarse)
        if coarse:
            return self.plan_preposition(servo, images, actual, latest, fixed, sigma, after_coarse=True)
        _, target, normal, _ = latest
        gap, lateral, turn = Approach.errors(actual, target, normal)
        check_start_range(gap, np.linalg.norm(lateral), np.linalg.norm(turn))
        if github:
            self.publish("github_handoff_check")
            self.github_handoff = self.make_github_handoff(servo, actual, latest, sigma)
            note = "已进入 GitHub 精跟随范围，已保存通过关节连续性检查的悬停路线。"
        else:
            servo.check_fine_route(actual, target, normal)
            note = ""
        return {"phase": "prepositioned", "note": note + f"实测法向距离 {gap * 1000:.0f} mm，"
                f"横向偏差 {np.linalg.norm(lateral) * 1000:.0f} mm，腕部角度差 {degrees(np.linalg.norm(turn)):.1f}°。"}

    def return_loaded(self, servo, offset, observation, return_points):
        self.publish("return_check")
        self.stop.wait(SUCTION_SETTLE_TIME)
        self.cancelled()
        servo.ready(offset, holding=True)
        servo.open_line(holding=True)
        actual = servo.feedback.snapshot("Stopped").flange
        _, target, normal, _ = observation
        route = tuple(reversed(return_points))
        if (route[0][:3, 3] - actual[:3, 3]) @ normal < -.001:
            raise RuntimeError("带载回位的首段朝向工件，已保持两路吸盘开启并停在抓取位。")
        previous = actual
        for goal in route:
            servo.validate_path(previous, goal, "带载回位路线")
            previous = goal
        for goal in route:
            start = servo.feedback.snapshot("Stopped").flange
            start_gap = (start[:3, 3] - target[:3, 3]) @ normal
            end_gap = (goal[:3, 3] - target[:3, 3]) @ normal
            floor = max(-.003, min(start_gap, end_gap) - .002)
            speed = .004 if min(start_gap, end_gap) < .015 else .015
            self.follow_line(servo, start, goal, observation, returning=True, speed=speed, min_gap=floor)
        servo.close()

    def follow_line(self, servo, start, goal, observation, *, picking=False, returning=False, speed=.015,
                    min_gap=.045, trial=None, coarse=False):
        current = servo.feedback.snapshot("Stopped")
        actual = current.flange
        if (not current.line_idle or np.linalg.norm(actual[:3, 3] - start[:3, 3]) > .002
                or np.linalg.norm(rotation_error(actual, start)) > radians(2)):
            raise RuntimeError("MoveLine 实际起点与已检查起点不一致，或运动队列非空。")
        translation = goal[:3, 3] - actual[:3, 3]
        rotation = rotation_error(goal, actual)
        travel, turn = np.linalg.norm(translation), np.linalg.norm(rotation)
        if travel <= .001 and turn <= .01:
            return
        servo.validate_path(actual, goal, "执行 MoveLine 线段")
        current = servo.feedback.snapshot("Stopped")
        if (not current.line_idle or np.linalg.norm(current.flange[:3, 3] - actual[:3, 3]) > .001
                or np.linalg.norm(rotation_error(current.flange, actual)) > radians(.5)):
            raise RuntimeError("MoveLine 下发前机械臂位姿或队列发生变化。")

        if travel < .001 and turn > 1e-4:
            velocity = min(LINE_ANGULAR_SPEED, speed / .10)
            acceleration = LINE_ANGULAR_ACCELERATION
            expected_time = turn / velocity
        else:
            velocity = min(speed, LINE_ANGULAR_SPEED * travel / max(turn, 1e-9))
            acceleration = LINE_ACCELERATION
            expected_time = (travel + servo.line_radius * turn) / velocity
        sent_at = monotonic()
        servo.start_line(goal, acceleration, velocity)
        deadline = sent_at + max(8., 1.8 * expected_time + 4.)
        quiet_since = None
        started = False
        _, target, normal, _ = observation
        direction = translation / travel if travel >= .001 else None
        phase = "returning" if returning else "fixed_tracking" if picking else "coarse_prepositioning" if coarse else "fixed_prepositioning"
        while monotonic() < deadline:
            self.cancelled()
            state = servo.feedback.snapshot("Stopped")
            if state.started < sent_at:
                self.stop.wait(.025)
                continue
            if trial is not None:
                trial.sample(state)
            measured = state.flange
            if direction is None:
                progress = float(rotation_error(measured, actual) @ rotation) / turn**2
            else:
                progress = float((measured[:3, 3] - actual[:3, 3]) @ direction) / travel
            expected = pose_between(actual, goal, np.clip(progress, 0., 1.))
            if (np.linalg.norm(measured[:3, 3] - expected[:3, 3]) > .008
                    or np.linalg.norm(rotation_error(expected, measured)) > radians(6)
                    or (measured[:3, 3] - target[:3, 3]) @ normal < min_gap):
                raise RuntimeError("MoveLine 末端偏离已验证线段或超出接近范围。")
            remaining = np.linalg.norm(goal[:3, 3] - measured[:3, 3])
            # Exec ID confirms the official example's arrival handshake. Short segments
            # may finish between feedback samples, so measured progress also counts.
            started = started or not state.line_idle or progress > .10
            if not started and monotonic() - sent_at >= LINE_START_TIMEOUT:
                raise RuntimeError("MoveLine 已提交，控制柜未确认启动或出现实际位移。")
            self.publish(phase, remaining_mm=round(remaining * 1000, 1))
            if (started and state.line_idle and remaining <= .0015
                    and np.linalg.norm(rotation_error(goal, measured)) <= radians(1)
                    and np.max(np.abs(state.joint_speeds)) <= SETTLE_SPEED):
                quiet_since = state.started if quiet_since is None else quiet_since
                if state.started - quiet_since >= SETTLE_TIME:
                    servo.line_active = False
                    return
            else:
                quiet_since = None
            self.stop.wait(.025)
        raise RuntimeError("MoveLine 在限定时间内未到达线段终点并停稳。")

    def follow_segment(self, servo, images, start, candidate, observation, *, moving=None):
        travel = np.linalg.norm(candidate[:3, 3] - start[:3, 3])
        rotation = np.linalg.norm(rotation_error(candidate, start))
        cruise_time = max(travel / .015, rotation / .08, .5)
        ramp = min(1., cruise_time)
        duration = cruise_time + ramp if moving is not None else 1.875 * cruise_time
        begin = deadline = next_health = monotonic()
        trajectory_time = 0.
        quiet_since = None
        last_command = start
        anchor = observation[1]
        while monotonic() < begin + duration * 1.25 + 2.:
            self.cancelled()
            cycle = monotonic()
            if cycle > deadline + .022:
                raise RuntimeError("沿已验证的线段移动时，伺服循环调度中断。")
            actual, update = images.sample(servo)
            if moving is not None:
                observation, _ = self.moving_update(moving, observation, update, actual)
            elif update:
                observation = update
            stamp, target, normal, depth = observation
            age = time() - stamp
            if not 0 <= age <= MAX_FRAME_AGE:
                raise RuntimeError("预对位时标签丢失或画面过期，已中止。")
            if moving is not None:
                self.check_tracking_displacement(target, anchor)
                if (candidate[:3, 3] - target[:3, 3]) @ normal < .045:
                    raise RuntimeError("移动板已靠近预对位点，剩余路线间隙不足。")
            elif (np.linalg.norm(target[:3, 3] - anchor[:3, 3]) > .015
                  or np.linalg.norm(rotation_error(target, anchor)) > radians(8)):
                raise RuntimeError("预对位时标签位置或角度变动，已中止。")
            if (np.linalg.norm(actual[:3, 3] - last_command[:3, 3]) > .010
                    or np.linalg.norm(rotation_error(actual, last_command)) > radians(5)
                    or (actual[:3, 3] - target[:3, 3]) @ normal < .045):
                raise RuntimeError("末端偏离已验证的线段或超出接近范围，已中止。")
            if servo.feedback is None and cycle >= next_health:
                servo.healthy(True)
                servo.check("RobotManage.getOperationalMode", "Manual")
                next_health = cycle + .25
            remaining = np.linalg.norm(candidate[:3, 3] - actual[:3, 3])
            metrics = {} if moving is None else self.moving_metrics(moving, actual, observation)
            self.publish("prepositioning" if moving is None else "moving_prepositioning",
                         depth_mm=round(depth * 1000, 1), age_ms=round(age * 1000),
                         remaining_mm=round(remaining * 1000, 1), **metrics)
            if (trajectory_time >= duration and remaining < .002
                    and np.linalg.norm(rotation_error(candidate, actual)) < radians(2) and servo.motion_is_quiet()):
                quiet_since = cycle if quiet_since is None else quiet_since
                if cycle - quiet_since >= SETTLE_TIME:
                    return
            else:
                quiet_since = None
            elapsed = min(trajectory_time + PERIOD, duration)
            fraction = (smooth_progress(elapsed / duration) if moving is None
                        else ramp_progress(elapsed, duration, ramp))
            command = pose_between(start, candidate, fraction)
            # Never catch up by squeezing a delayed setpoint into a shorter period.
            deadline = cycle + PERIOD
            scale = servo.send(command, min(deadline - .010, monotonic() + (MAX_FRAME_AGE - (time() - stamp))),
                               actual=actual)
            trajectory_time += PERIOD * scale
            last_command = command if scale == 1. else pose_between(actual, command, scale)
            self.stop.wait(max(0., deadline - monotonic()))
        raise RuntimeError("未在限定时间内到达已验证的线段终点。")

    def moving_update(self, moving, previous, update, actual, *, defer_speed=False):
        if update is not None and update[0] - previous[0] > MAX_FRAME_AGE:
            raise RuntimeError("移动板的连续视觉反馈已过期，伺服已中断。")
        accepted = update is not None and moving.update(update)
        observation = update if accepted else previous
        if not moving.ready:
            raise RuntimeError("移动板连续观测不足，无法估计板速，伺服已中断。")
        if not defer_speed:
            issue = self.moving_speed_issue(moving, actual, observation)
            if issue:
                raise RuntimeError(issue)
        return observation, accepted

    def track(self, servo, images, origin, anchor, observation, *, moving=None, finish_at=None,
              allow_recheck=False):
        approach = Approach()
        plan = MovingJointPlan() if moving is not None else None
        deadline = next_health = monotonic()
        ends = deadline + 38 if finish_at is None else finish_at
        converged = None
        slow_since = None
        quiet_since = None
        target = observation[1].copy()
        while monotonic() < ends:
            self.cancelled()
            cycle = monotonic()
            if cycle > deadline + .022:
                raise RuntimeError("伺服循环调度中断。")
            actual, update = images.sample(servo)
            if moving is not None:
                observation, accepted = self.moving_update(moving, observation, update, actual)
            else:
                accepted = update is not None
                if accepted:
                    observation = update
                    target[:3, 3] += .42 * (update[1][:3, 3] - target[:3, 3])
                    delta = rotation_error(update[1], target)
                    target[:3, :3] = cv2.Rodrigues(.35 * delta)[0] @ target[:3, :3]
            stamp, raw_target, raw_normal, depth = observation
            now = time()
            age = now - stamp
            if not 0 <= age <= MAX_FRAME_AGE:
                raise RuntimeError("标签丢失、遮挡或画面过期，伺服已中断。")
            self.check_tracking_displacement(raw_target, anchor)
            if servo.feedback is None and cycle >= next_health:
                servo.healthy(True)
                next_health = cycle + .25
            if moving is None:
                capture_window = True
                command, gap, slip, angle = approach.step(actual, target, raw_normal, PERIOD)
                metrics = {}
            else:
                # Require sustained low speed before closing the gap, exit on the first bad fit.
                if not accepted or not moving.capture_window:
                    slow_since = None
                elif slow_since is None:
                    slow_since = stamp
                capture_window = slow_since is not None and stamp - slow_since >= MOVING_CAPTURE_DWELL
                target, normal = moving.predict(now)
                if allow_recheck and accepted:
                    shift = target[:3, 3] - anchor[:3, 3]
                    along_board = shift - normal * (shift @ normal)
                    distance = np.linalg.norm(along_board)
                    # Leave room for the stop and the stationary observation window.
                    if (distance >= .026 and along_board @ moving.velocity > .014 * distance
                            and (actual[:3, 3] - raw_target[:3, 3]) @ raw_normal >= .055
                            and (actual[:3, 3] - origin[:3, 3]) @ along_board > .010 * distance):
                        raise RecheckFollowRoute
                # Reserve tangential velocity for tracking. Increase clearance before
                # reaching the near-field limit instead of chasing the board down.
                ratio = max(moving.speed / APPROACH_SPEED, moving.turn_speed / APPROACH_TURN_SPEED)
                standoff = MOVING_HOLD_GAP + .048 * np.clip((ratio - .45) / .40, 0., 1.)
                if moving.follow_only:
                    standoff = max(standoff, float((actual[:3, 3] - target[:3, 3]) @ normal))
                command, gap, slip, angle = approach.step(
                    actual, target, normal, PERIOD, min_gap=0. if capture_window else standoff,
                    board_velocity=moving.velocity, board_omega=moving.omega,
                )
                if moving.follow_only and (command[:3, 3] - raw_target[:3, 3]) @ raw_normal < FAST_FOLLOW_GAP:
                    raise RuntimeError("快速跟随的预期间隙不足 45 mm，已停止靠近。")
                metrics = self.moving_metrics(moving, actual, observation)
                metrics.update(capture_window=capture_window, ik_solves=plan.solves, servo_sends=plan.sends)
            if (gap < -.005 or np.linalg.norm(command[:3, 3] - origin[:3, 3]) > MAX_REACH
                    or (command[:3, 3] - raw_target[:3, 3]) @ raw_normal < -.005):
                raise RuntimeError("末端超出本轮允许的接近范围。")
            matching = (capture_window and abs(gap) < .0025 and slip < .0025 and angle < CONTACT_ANGLE_LIMIT
                        and self.at_contact(actual, raw_target, depth, images.calibration))
            if accepted:
                converged = (stamp if converged is None else converged) if matching else None
            if not matching:
                converged = None
            self.publish("tracking", gap_mm=round(gap * 1000, 1), lateral_mm=round(slip * 1000, 1),
                         depth_mm=round(depth * 1000, 1), age_ms=round(age * 1000), **metrics)
            settling = converged is not None and stamp - converged > .28
            if settling:
                command = actual
                self.publish("settling")
                if servo.motion_is_quiet():
                    quiet_since = cycle if quiet_since is None else quiet_since
                    if cycle - quiet_since >= SETTLE_TIME:
                        servo.close()
                        return
                else:
                    quiet_since = None
            else:
                quiet_since = None
            deadline = cycle + PERIOD
            phase = None if moving is None else (moving.follow_only, capture_window, settling, accepted)
            if plan is not None and plan.goal is not None:
                # The previous goal may no longer meet clearance after the board moved.
                floor = FAST_FOLLOW_GAP if moving.follow_only else -.005
                if (plan.command[:3, 3] - raw_target[:3, 3]) @ raw_normal < floor:
                    plan.goal, plan.pending = None, False
            servo.send(command, min(deadline - .010, monotonic() + (MAX_FRAME_AGE - (time() - stamp))),
                       actual=actual, plan=plan, phase=phase, stamp=stamp)
            self.stop.wait(max(0, deadline - monotonic()))
        raise RuntimeError("本轮未在限定时间内达到抓取条件。")

    @staticmethod
    def at_contact(actual, goal, depth, calibration, *, depth_limit=CONTACT_DEPTH_LIMIT,
                   position_limit=CONTACT_POSITION_LIMIT, angle_limit=CONTACT_ANGLE_LIMIT):
        return (abs(depth - calibration.depth) <= depth_limit
                and np.linalg.norm(actual[:3, 3] - goal[:3, 3]) < position_limit
                and np.linalg.norm(rotation_error(goal, actual)) < angle_limit)

    def engage_fixed(self, servo, images, anchor, normal):
        """Use the checked static target and measured, stationary flange pose."""
        self.cancelled()
        servo.ready(images.calibration.tcp_offset)
        for _ in range(2):
            self.cancelled()
            _, observation = images.sample(servo)
            if observation is not None:
                _, goal, _, _ = observation
                if (np.linalg.norm(goal[:3, 3] - anchor[:3, 3]) > .009
                        or np.linalg.norm(rotation_error(goal, anchor)) > radians(6)):
                    raise RuntimeError("到位后发现标签相对规划位置发生变化，抓取已取消。")
                break
            self.stop.wait(OBSERVATION_PERIOD)

        actual = flange_transform(servo.read("RobotState.getToolPose"))
        servo.check("RobotState.isSteady", True)
        gap, lateral, angle = Approach.errors(actual, anchor, normal)
        if (not -.003 <= gap <= FIXED_SUCTION_GAP or np.linalg.norm(lateral) > FIXED_SUCTION_LATERAL
                or np.linalg.norm(angle) > FIXED_SUCTION_ANGLE):
            raise RuntimeError(f"停稳位置超出静态吸取范围，法向距离 {gap * 1000:.1f} mm，"
                               f"横向偏差 {np.linalg.norm(lateral) * 1000:.1f} mm，"
                               f"姿态差 {degrees(np.linalg.norm(angle)):.1f}°。")
        self.energize_suction(servo)

    def engage(self, servo, images, *, moving=None):
        end = monotonic() + 2
        while monotonic() < end:
            self.cancelled()
            if servo.read("RobotState.isSteady") is True:
                break
            self.stop.wait(.04)
        else:
            raise RuntimeError("控制柜未确认机械臂停稳。")
        servo.ready(images.calibration.tcp_offset)
        confirmed = []
        while monotonic() < end and len(confirmed) < 4:
            self.cancelled()
            actual, observation = images.sample(servo)
            if observation:
                if moving is not None:
                    if not moving.update(observation):
                        self.stop.wait(PERIOD)
                        continue
                    if not moving.capture_window:
                        raise CaptureWindowLost("开阀前标定板移出低速吸取窗口。")
                stamp, goal, _, depth = observation
                matching = self.at_contact(actual, goal, depth, images.calibration)
                # One small outlier is allowed, but the latest frame must meet the contact limits.
                if not matching and not self.at_contact(actual, goal, depth, images.calibration,
                                                        depth_limit=.010, position_limit=.006,
                                                        angle_limit=radians(4.5)):
                    if moving is not None:
                        raise CaptureWindowLost("开阀前标定板已偏离吸取位置。")
                    raise RuntimeError("停稳后视觉偏差过大，抓取已取消。")
                confirmed.append(matching)
                if matching and sum(confirmed) >= 3:
                    break
            self.stop.wait(PERIOD)
        else:
            if len(confirmed) < 3:
                raise RuntimeError("停稳后未取得足够的新画面。")
            raise RuntimeError("停稳后视觉复查未通过，抓取已取消。")
        if not 0 <= time() - stamp <= .09:
            raise RuntimeError("停稳后未取得足够的新画面。")
        self.energize_suction(servo)

    def energize_suction(self, servo):
        self.cancelled()
        self.publish("valve")
        self.cancelled()
        for index, name in SUCTION_OUTPUTS.items():
            try:
                self.cancelled()
                servo.command("IoControl.setStandardDigitalOutput", index, True)
            except Cancelled:
                if index == 0:
                    raise
                self.report_suction_error(servo, f"已停止发送 {name} 的开启命令。")
            except (RuntimeError, OSError, ValueError, HTTPException) as error:
                self.report_suction_error(servo, f"{name} 开启命令未确认。 {error}")

        # Only read back after issuing both writes. An uncertain write is never retried or rolled back.
        end = monotonic() + 1
        states = {}
        while monotonic() < end:
            try:
                states = servo.suction_states()
            except (RuntimeError, OSError, ValueError, HTTPException) as error:
                self.report_suction_error(servo, f"两路输出的回读异常。 {error}", states={})
            if all(states.values()):
                return
            sleep(.05)
        self.report_suction_error(servo, "两路输出未都回读为 ON。", states=states)

    @staticmethod
    def report_suction_error(servo, message, *, states=None):
        if states is None:
            try:
                states = servo.suction_states()
            except (RuntimeError, OSError, ValueError, HTTPException):
                states = {}
        labels = {True: "ON", False: "OFF", None: "未知"}
        detail = "，".join(f"{name} {labels[states.get(name)]}" for name in SUCTION_OUTPUTS.values())
        raise RuntimeError(f"{message} 控制柜回读 {detail}。请在示教器上检查。")


class PickObservations:
    def __init__(self, preview, calibration, *, moving=False, follow_only=False):
        self.preview, self.calibration = preview, calibration
        self.moving = moving
        self.follow_only = follow_only
        self.detector = TagCamera("d405_wrist").detector
        self.buffer = FlangePoseBuffer(max_gap=.11, capacity=12)
        self.previous_stamp = 0.
        self.clock_difference = time() - monotonic()
        self.tag_to_pick = None
        self.intrinsics = None
        self.last_issue = "尚未采样"
        self.waiting_sync = False

    def sample(self, servo):
        if servo.feedback is None:
            start = monotonic()
            flange = flange_transform(servo.read("RobotState.getToolPose"))
            end = monotonic()
            if abs(time() - end - self.clock_difference) > .035:
                raise RuntimeError("系统时钟变动，无法同步相机和机械臂。")
            if end - start > .055:
                raise RuntimeError("法兰反馈延迟过大。")
            stamp = self.clock_difference + (start + end) / 2
            self.buffer.add(stamp, flange)
            flange_at = self.buffer.at
        else:
            state = servo.feedback.snapshot()
            flange, stamp = state.flange, state.stamp
            flange_at = servo.feedback.flange_at
        frame = self.preview.tag_before(stamp)
        self.waiting_sync = frame is None or frame.stamp <= self.previous_stamp
        if self.waiting_sync or time() - frame.stamp > MAX_FRAME_AGE:
            self.last_issue = "没有新鲜的同步图像"
            return flange, None
        previous = self.previous_stamp
        self.previous_stamp = frame.stamp
        observation = self._estimate(frame, flange_at)
        # At 60 fps several frames may arrive between two servo ticks. If the
        # latest pose is ambiguous, try an unused frame from this same period.
        if self.follow_only:
            for _ in range(2):
                if observation is not None or self.last_issue != "标签角点与深度未能解出可靠姿态":
                    break
                frame = self.preview.tag_before(np.nextafter(frame.stamp, -np.inf))
                if (frame is None or frame.stamp <= previous or self.previous_stamp - frame.stamp > .045
                        or not 0 <= time() - frame.stamp <= MAX_FRAME_AGE):
                    break
                observation = self._estimate(frame, flange_at)
        return flange, observation

    def _estimate(self, frame, flange_at):
        if frame.serial != self.calibration.serial:
            raise RuntimeError("当前 D405 与手眼标定的相机序列号不一致。")
        corners = frame.corners
        if corners is None:
            self.last_issue = "未检测到唯一的 ID 0"
            return None
        if np.any(corners < 4) or np.any(corners > [WIDTH - 5, HEIGHT - 5]):
            self.last_issue = "标签边角过于靠近画面边缘"
            return None
        if frame.depth is None or not .07 <= frame.depth <= .50:
            self.last_issue = "标签中心缺少有效深度"
            return None
        try:
            base_flange = flange_at(frame.stamp)
        except ValueError:
            self.last_issue = "曝光时刻缺少可插值的法兰位姿"
            return None
        if self.tag_to_pick is None:
            self.intrinsics = frame.intrinsics
            self.tag_to_pick = self.calibration.tag_to_pick(frame.intrinsics, self.detector)
        estimate = camera_tag(corners, frame.depth, frame.intrinsics, self.calibration.size, frame.depth_support,
                              refine_ambiguous=self.follow_only)
        if estimate is not None and self.moving:
            estimate = moving_tag_position(estimate, frame.depth, frame.intrinsics, frame.depth_support)
        if estimate is None:
            self.last_issue = "标签角点与深度未能解出可靠姿态"
            return None
        self.last_issue = None
        tag = base_flange @ self.calibration.flange_camera @ estimate
        return frame.stamp, tag @ self.tag_to_pick, -tag[:3, 1], frame.depth

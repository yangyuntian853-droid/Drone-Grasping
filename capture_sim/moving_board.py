"""Estimate short-horizon board motion from exposure-timed poses in robot base coordinates."""

from collections import deque
from math import radians

import cv2
import numpy as np


FIT_WINDOW = .42
MIN_FIT_SPAN = .15
MAX_PREDICTION_TIME = .10
MAX_BOARD_SPEED = .035
MAX_BOARD_TURN_SPEED = radians(12)
APPROACH_SPEED = .020
APPROACH_TURN_SPEED = radians(8)
FAST_FOLLOW_GAP = .045
CAPTURE_SPEED = .004
CAPTURE_TURN_SPEED = radians(2)


def fit_motion(times, values, tolerance):
    """Huber fit at the last exposure. Keep the ordinary slope for contact checks."""
    weights = np.ones(len(times))
    for iteration in range(3):
        weights /= weights.sum()
        mean_time = weights @ times
        centered = times - mean_time
        slope = (weights * centered) @ values / (weights @ (centered * centered))
        intercept = weights @ values - mean_time * slope
        errors = np.linalg.norm(values - intercept - times[:, None] * slope, axis=1)
        if iteration == 0:
            ordinary = slope
        if errors.max() <= tolerance:
            break
        weights = tolerance / np.maximum(tolerance, errors)
    return intercept, slope, float(errors.max()), ordinary


class MovingBoard:
    def __init__(self, *, follow_limits=None):
        self.follow_limits = follow_limits or (MAX_BOARD_SPEED, MAX_BOARD_TURN_SPEED)
        self.samples = deque(maxlen=18)
        self.pose = None
        self.velocity = np.zeros(3)
        self.omega = np.zeros(3)
        self.raw_velocity = np.zeros(3)
        self.raw_omega = np.zeros(3)
        self.ready = False
        self.position_error = self.angle_error = np.inf

    @property
    def span(self):
        return self.samples[-1][0] - self.samples[0][0] if self.samples else 0.

    @property
    def speed(self):
        return float(np.linalg.norm(self.velocity))

    @property
    def turn_speed(self):
        return float(np.linalg.norm(self.omega))

    @property
    def follow_only(self):
        return self.speed > APPROACH_SPEED or self.turn_speed > APPROACH_TURN_SPEED

    def speed_limits(self, gap):
        if gap < FAST_FOLLOW_GAP:
            return APPROACH_SPEED, APPROACH_TURN_SPEED
        return self.follow_limits

    @property
    def capture_window(self):
        return (self.ready and self.position_error <= .004 and self.angle_error <= radians(3)
                and max(self.speed, np.linalg.norm(self.raw_velocity)) <= CAPTURE_SPEED
                and max(self.turn_speed, np.linalg.norm(self.raw_omega)) <= CAPTURE_TURN_SPEED)

    def update(self, observation):
        stamp, measured, normal, _ = observation
        if self.samples and stamp <= self.samples[-1][0]:
            return False
        if self.ready:
            predicted, _ = self.predict(stamp)
            if (np.linalg.norm(measured[:3, 3] - predicted[:3, 3]) > .012
                    or np.linalg.norm(cv2.Rodrigues(measured[:3, :3] @ predicted[:3, :3].T)[0]) > radians(7)):
                return False

        self.samples.append((stamp, measured.copy()))
        while stamp - self.samples[0][0] > FIT_WINDOW:
            self.samples.popleft()
        self.stamp = stamp
        self.pose = measured.copy()
        self.local_normal = measured[:3, :3].T @ normal
        self.ready = len(self.samples) >= 4 and stamp - self.samples[0][0] >= MIN_FIT_SPAN
        if not self.ready:
            self.velocity.fill(0.)
            self.omega.fill(0.)
            return True

        times = np.asarray([when - stamp for when, _ in self.samples])
        positions = np.asarray([pose[:3, 3] for _, pose in self.samples])
        rotations = np.asarray([cv2.Rodrigues(pose[:3, :3] @ measured[:3, :3].T)[0].ravel()
                                for _, pose in self.samples])
        translation, self.velocity, self.position_error, self.raw_velocity = fit_motion(times, positions, .002)
        turn, self.omega, self.angle_error, self.raw_omega = fit_motion(times, rotations, radians(.7))
        self.pose[:3, 3] = translation
        self.pose[:3, :3] = cv2.Rodrigues(turn)[0] @ measured[:3, :3]
        return True

    def predict(self, now):
        horizon = min(max(0., now - self.stamp), MAX_PREDICTION_TIME)
        return self._extrapolate(horizon)

    def _extrapolate(self, horizon):
        pose = self.pose.copy()
        pose[:3, 3] += horizon * self.velocity
        pose[:3, :3] = cv2.Rodrigues(horizon * self.omega)[0] @ pose[:3, :3]
        return pose, pose[:3, :3] @ self.local_normal

    def forecast(self, now, ahead):
        """Extrapolate a candidate only. Never advance the observation clock."""
        if not self.ready or not 0 <= ahead <= .70:
            raise ValueError("预测需要连续观测，且预测时长不能超过 700 ms。")
        return self._extrapolate(min(max(0., now - self.stamp), MAX_PREDICTION_TIME) + ahead)


class HoverIntercept:
    """Choose a moving hover point, switching to velocity matching near alignment."""

    GAP = .080
    FLOOR = .055
    HORIZONS = (.12, .18, .25, .35, .50, .70)

    def __init__(self):
        self.tracking = False
        self.horizon = 0.
        self.next_plan = 0.
        self.velocity = np.zeros(3)
        self.omega = np.zeros(3)

    @classmethod
    def hover(cls, pose, normal):
        goal = pose.copy()
        goal[:3, 3] += cls.GAP * normal
        return goal

    @staticmethod
    def errors(actual, goal):
        return (np.linalg.norm(goal[:3, 3] - actual[:3, 3]),
                np.linalg.norm(cv2.Rodrigues(goal[:3, :3] @ actual[:3, :3].T)[0]))

    def aim(self, moving, actual, now, anchor, visible):
        pose, axis = moving.predict(now)
        distance, angle = self.errors(actual, self.hover(pose, axis))
        # Hysteresis prevents toggling on millimetre-scale measurement noise.
        self.tracking = bool(distance < (.008 if self.tracking else .004)
                             and angle < radians(4 if self.tracking else 2))
        if (self.tracking or moving.position_error > .004 or moving.angle_error > radians(3)
                or (moving.speed < .001 and moving.turn_speed < radians(.5))):
            self.horizon = self.next_plan = 0.
        elif (now >= self.next_plan or np.linalg.norm(moving.velocity - self.velocity) > .005
              or np.linalg.norm(moving.omega - self.omega) > radians(3)):
            self.next_plan = now + .18
            self.velocity, self.omega = moving.velocity.copy(), moving.omega.copy()
            self.horizon = 0.
            for dt in self.HORIZONS:
                candidate, normal = moving.forecast(now, dt)
                goal = self.hover(candidate, normal)
                travel, turn = self.errors(actual, goal)
                if travel > .025 * dt or turn > .14 * dt:
                    continue
                if visible(candidate, normal, goal):
                    self.horizon = dt
                    break
        if self.horizon:
            future, normal = moving.forecast(now, self.horizon)
            shift, turn = self.errors(anchor, future)
            if shift <= .045 and turn <= radians(14):
                return future, normal, self.horizon
            self.horizon = 0.
        return pose, axis, 0.

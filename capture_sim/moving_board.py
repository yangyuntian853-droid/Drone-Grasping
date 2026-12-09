"""Estimate short-horizon board motion from exposure-timed poses in robot base coordinates."""

from collections import deque
from math import radians

import cv2
import numpy as np


FIT_WINDOW = .42
MIN_FIT_SPAN = .15
MAX_PREDICTION_TIME = .10
MAX_BOARD_SPEED = .020
MAX_BOARD_TURN_SPEED = radians(8)
CAPTURE_SPEED = .004
CAPTURE_TURN_SPEED = radians(2)


class MovingBoard:
    def __init__(self):
        self.samples = deque(maxlen=18)
        self.pose = None
        self.velocity = np.zeros(3)
        self.omega = np.zeros(3)
        self.ready = False
        self.position_error = self.angle_error = np.inf

    @property
    def speed(self):
        return float(np.linalg.norm(self.velocity))

    @property
    def capture_window(self):
        return (self.ready and self.position_error <= .004 and self.angle_error <= radians(3)
                and self.speed <= CAPTURE_SPEED and np.linalg.norm(self.omega) <= CAPTURE_TURN_SPEED)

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
        centered = times - times.mean()
        weights = centered / (centered @ centered)
        positions = np.asarray([pose[:3, 3] for _, pose in self.samples])
        rotations = np.asarray([cv2.Rodrigues(pose[:3, :3] @ measured[:3, :3].T)[0].ravel()
                                for _, pose in self.samples])
        self.velocity = weights @ positions
        self.omega = weights @ rotations
        translation = positions.mean(axis=0) - times.mean() * self.velocity
        turn = rotations.mean(axis=0) - times.mean() * self.omega
        self.pose[:3, 3] = translation
        self.pose[:3, :3] = cv2.Rodrigues(turn)[0] @ measured[:3, :3]
        self.position_error = np.max(np.linalg.norm(positions - translation - times[:, None] * self.velocity, axis=1))
        self.angle_error = np.max(np.linalg.norm(rotations - turn - times[:, None] * self.omega, axis=1))
        return True

    def predict(self, now):
        horizon = min(max(0., now - self.stamp), MAX_PREDICTION_TIME)
        pose = self.pose.copy()
        pose[:3, 3] += horizon * self.velocity
        pose[:3, :3] = cv2.Rodrigues(horizon * self.omega)[0] @ pose[:3, :3]
        return pose, pose[:3, :3] @ self.local_normal

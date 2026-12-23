"""Adaptive visual lead and causal, C2 joint interpolation for hover-only MPC."""

from copy import copy

import cv2
import numpy as np


SUBSTEPS = 2
_U = np.arange(1, SUBSTEPS + 1) / SUBSTEPS
# Uniform cubic B-spline. Consecutive spans share three control points. Its
# derivatives are convex combinations of knot differences scaled by the period.
_BASIS = np.column_stack(((1-_U)**3, 4-6*_U**2+3*_U**3,
                          1+3*_U+3*_U**2-3*_U**3, _U**3)) / 6.


class JointSpline:
    def __init__(self, start):
        self.history = np.tile(start, (3, 1))

    def span(self, knot):
        points = np.vstack((self.history, knot))
        if points.shape != (4, 6) or not np.isfinite(points).all():
            raise ValueError("双频 MPC 关节控制点无效。")
        self.history = points[1:].copy()
        return _BASIS @ points


def smooth(value, lower, upper):
    u = float(np.clip((value-lower)/(upper-lower), 0., 1.))
    return u*u*(3.-2.*u)


class AdaptiveForecast:
    """Filter only the optimizer input. Safety checks always use the original fit."""

    def __init__(self):
        self.stamp = None
        self.v = np.zeros(3)
        self.w = np.zeros(3)
        self.weights = (0., 0.)
        self.variance = np.zeros(2)

    def update(self, board):
        if self.stamp is not None and board.stamp <= self.stamp:
            return self.estimate
        if not board.ready or not np.isfinite([board.position_error, board.angle_error]).all():
            raise RuntimeError("自适应 MPC 缺少连续的有效视觉拟合。")
        dt = .06 if self.stamp is None else board.stamp - self.stamp
        alpha = 1. - .45 ** (dt/.06)
        self.v += alpha * (board.velocity - self.v)
        self.w += alpha * (board.omega - self.w)
        # Fade lead before the common MPC fit-quality cutoff. Translation
        # and rotation have independent noise floors and motion confidence.
        quality = (1.-smooth(board.position_error, .0015, .004)) * (
            1.-smooth(board.angle_error, np.deg2rad(1.), np.deg2rad(3.)))
        linear = quality * smooth(np.linalg.norm(self.v), .002, .005)
        angular = quality * smooth(np.linalg.norm(self.w), .018, .055)
        filtered = copy(board)
        filtered.pose = board.pose.copy()
        filtered.velocity = linear * self.v
        filtered.omega = angular * self.w
        filtered.translation_confidence = linear
        # Isotropic Kalman position / local rotation corrections, with
        # velocity from the robust fit as input and residual-based noise.
        noise = np.maximum([board.position_error * .5, board.angle_error * .5],
                           [.00035, np.deg2rad(.2)]) ** 2
        if self.stamp is not None:
            prior, _ = self.estimate.predict(board.stamp)
            process = np.array([.00015+.0018*linear, np.deg2rad(.08+angular)]) ** 2
            self.variance += process * (dt/.06)
            gain = self.variance / (self.variance + noise)
            self.variance *= 1.-gain
            filtered.pose[:3, 3] = prior[:3, 3] + gain[0]*(board.pose[:3, 3]-prior[:3, 3])
            delta = cv2.Rodrigues(board.pose[:3, :3] @ prior[:3, :3].T)[0]
            filtered.pose[:3, :3] = cv2.Rodrigues(gain[1]*delta)[0] @ prior[:3, :3]
        else:
            self.variance = noise
        self.stamp, self.estimate = board.stamp, filtered
        self.weights = linear, angular
        return filtered

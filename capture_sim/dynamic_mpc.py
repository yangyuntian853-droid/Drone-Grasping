"""Speed scheduling for the dynamic, non-contact zone mode only."""
from math import degrees, radians, sqrt

import numpy as np

from .moving_board import HoverIntercept


# Both signs of each row are used. For sorted absolute components x >= y >= z
# the gauge is x + (sqrt(2)-1)*(y+z). It dominates the Euclidean norm on
# the rays (1,0,0), (1,1,0), (1,1,1), hence on their nonnegative cone.
FACETS = np.array([np.roll([1., a*(sqrt(2)-1), b*(sqrt(2)-1)], i)
                   for i in range(3) for a in (-1., 1.) for b in (-1., 1.)])
PEAK = np.array([.0246, .136])
BASE_TARGET = (.040, radians(14))
BURST_TARGET = (.055, radians(20))
BURST_TIME = .180


def braking_speed(room, decel, latency):
    """Planning estimate for v*latency + v²/(2a) <= room, not a certified stop."""
    return np.sqrt((decel*latency)**2 + 2*decel*np.maximum(room, 0.)) - decel*latency


class DynamicSpeed:
    def __init__(self, start):
        self.start = start.copy()
        self.feedback_age = self.image_age = self.ack = 0.
        self.metrics = {}
        self.burst_start = None
        self.rearm_at = 0.
        self.actual = start.copy()

    def admit(self, moving, actual, normal, now, accepted, zone):
        """Only fresh, recoverable tangential or yaw transients may exceed baseline."""
        moving.follow_limits = BASE_TARGET
        if moving.speed <= BASE_TARGET[0] and moving.turn_speed <= BASE_TARGET[1]:
            if self.burst_start is not None:
                self.rearm_at = now + .30
            self.burst_start = None
            return None
        if (not accepted or now < self.rearm_at or not 0 <= now-moving.stamp <= .080
                or moving.position_error > .0025 or moving.angle_error > radians(2)
                or max(moving.speed, np.linalg.norm(moving.raw_velocity)) > BURST_TARGET[0]
                or max(moving.turn_speed, np.linalg.norm(moving.raw_omega)) > BURST_TARGET[1]
                or abs(moving.velocity @ normal) > .020
                or abs(moving.raw_velocity @ normal) > .020):
            return None
        if self.burst_start is None:
            self.burst_start = now
        if not 0 <= now-self.burst_start < BURST_TIME:
            return None
        future, axis = moving.forecast(now, BURST_TIME)
        goal = HoverIntercept.hover(zone.project(future, actual), axis)
        lag, turn = HoverIntercept.errors(actual, goal)
        if lag > .012 or turn > radians(4):
            return None
        moving.follow_limits = BURST_TARGET
        return future, axis

    def limits(self, pose, jac, q, velocity, board, gaps, minimum, maximum, speed, *, floor=.058):
        if not np.all(np.isfinite([self.image_age, self.feedback_age, self.ack,
                                   board.position_error, board.angle_error])):
            raise RuntimeError("动态调速输入无效。")
        # Use a common length scale for angular and translational Jacobian rows.
        scaled = jac.copy()
        scaled[3:] *= .20
        singular = np.linalg.svd(scaled, compute_uv=False)
        conditioning = singular[-1] / max(singular[0], 1e-9)
        latency = .120 + max(self.image_age, self.feedback_age) + self.ack
        joint_room = np.minimum(q-minimum, maximum-q)
        joint_cap = np.minimum(speed, braking_speed(joint_room-.010, .32, latency))
        margins = {
            "视觉拟合": min(1. - max(0., board.position_error-.0015)/.005,
                            1. - max(0., board.angle_error-radians(1))/radians(4)),
            "通信与图像延迟": 1. - max(0., latency-.205)/.16,
            "关节余量": np.min(joint_room)/.10,
            "接近奇异位形": conditioning/.035,
        }
        reason = min(margins, key=margins.get)
        factor = np.clip(margins[reason], .40, 1.)
        shift, turn = np.maximum(HoverIntercept.errors(self.start, pose),
                                 HoverIntercept.errors(self.start, self.actual))
        # Only the explicitly selected pickup mode can change the surface offset.
        room = np.array([min(.240-shift, min(gaps[:3])-floor), radians(25)-turn])
        brake = braking_speed(room, np.array([.085, .45])/sqrt(3), latency)
        if np.any(brake <= 0) or np.any(joint_cap <= 0):
            raise RuntimeError("动态 MPC 制动余量不足，停止跟随。")
        # Quality changes should decelerate under the same acceleration/jerk
        # constraints. The hard braking envelope and peak always take priority.
        prior = np.max(np.abs((jac @ velocity).reshape(2, 3) @ FACETS.T), axis=1)
        target = PEAK * factor
        caps = np.minimum(np.minimum(brake, PEAK), np.maximum(target, prior + [.00012, .0005]))
        if np.any(brake < target) or np.any(joint_cap < speed):
            reason = "制动余量"
        elif factor >= 1.:
            reason = "正常追踪"
        self.metrics = dict(dynamic_linear=round(float(caps[0])*1000, 2),
                            dynamic_angular=round(degrees(caps[1]), 2),
                            dynamic_reason=reason, dynamic_latency_ms=round(latency*1000, 1),
                            dynamic_burst=self.burst_start is not None)
        return caps, joint_cap, factor

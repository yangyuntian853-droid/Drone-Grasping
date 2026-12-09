"""Motion core ported from aubo_control bdccd015/aubo_real_control/include/control_core.hpp."""

from math import cos, radians, sqrt

import numpy as np


FINE_ENTRY_DISTANCE = .100


class GithubFollow:
    """Coarse/fine hysteresis and the original speed and pose synchronization gates."""

    def __init__(self, gap):
        self.gap = gap
        self.follow = False
        self.ready = self.speed_ready = False
        self.enter = self.exit = 0
        self.dwell = self.speed_dwell = 0.

    @property
    def phase(self):
        if self.ready:
            return "SYNC_READY"
        if self.speed_ready:
            return "VELOCITY_SYNCHRONIZED"
        return "MATCH_SPEED" if self.follow else "APPROACH"

    @staticmethod
    def can_enter_fine(distance, sigma):
        return distance <= FINE_ENTRY_DISTANCE and 2 * sigma <= .025

    def step(self, face, target_velocity, normal, sigma, position, velocity, alignment, dt):
        delta = face - position
        distance = np.linalg.norm(delta)
        if not self.follow:
            self.enter = self.enter + 1 if self.can_enter_fine(distance, sigma) else 0
            if self.enter >= 2:
                self.follow, self.enter = True, 0
        else:
            self.exit = self.exit + 1 if distance >= .15 or 2 * sigma > .045 else 0
            if self.exit >= 2:
                self.follow, self.exit = False, 0

        inward = -normal
        self.gap_actual = float(delta @ inward)
        self.tangent = float(np.linalg.norm(delta - inward * self.gap_actual))
        self.speed_error = float(np.linalg.norm(velocity - target_velocity))
        speed_matches = self.follow and self.speed_error < .05 and 2 * sigma < .025
        self.speed_dwell = self.speed_dwell + dt if speed_matches else 0.
        self.speed_ready = self.speed_dwell >= .25
        sync = (speed_matches and self.tangent < .012 and abs(self.gap_actual - self.gap) < .01
                and alignment > cos(radians(8)))
        self.dwell = self.dwell + dt if sync else 0.
        self.ready = self.dwell >= .25

        goal = face + normal * self.gap
        if not self.follow:
            return goal
        command = target_velocity + 4 * (goal - position) + 2 * (target_velocity - velocity)
        clearance = self.gap_actual - 2 * sigma - .03 * sqrt(max(0., 1. - alignment**2))
        limit = min(.16, sqrt(.035**2 + .8 * max(0., clearance - .005)))
        if not self.ready and clearance < .035:
            limit = -min(.06, 3 * (.035 - clearance))
        closing = (command - target_velocity) @ inward
        if closing > limit:
            command += inward * (limit - closing)
        speed = np.linalg.norm(command)
        if speed > .15:
            command *= .15 / speed
        return position + .02 * command

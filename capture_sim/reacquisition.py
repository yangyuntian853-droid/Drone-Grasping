"""Bounded wrist-camera search below the calibrated swinging workpiece."""

from collections import deque

import mujoco
import numpy as np

from .aubo import inverse_kinematics
from .vision import PAYLOAD_HALF_EXTENTS


# Flange X/Y offsets from home (metres), camera heading and upward tilt (degrees).
# Start with a backward view to bring the full face into the depth image.
VIEWPOINTS = (
    (0., -.10, 0., 16.),
    (.13, .14, -28., 22.),
    (-.13, -.12, 28., 16.),
    (.16, -.035, -20., 16.),
    (-.16, -.035, 20., 16.),
)
LOWER_BY_M = .085
MAX_SEARCH_RATE_RAD_S = .70
POSE_TIMEOUT_S = 2.6
PAYLOAD_MOTION_MARGIN_M = .022
CAMERA_LINK_CLEARANCE_M = .006


class WristViewpointSearch:
    """Search a finite set of low viewpoints using robot position feedback.

    Clearance checks use the configured pivot, rod length, box dimensions and
    arm geometry. Current or future target simulator positions are not needed.
    """

    def __init__(self, world, pivot):
        self.world = world
        self.pivot = np.asarray(pivot, dtype=float)
        half_x, half_y, half_z = PAYLOAD_HALF_EXTENTS
        length = world.c.length
        self.sweep_inner = length-half_z-PAYLOAD_MOTION_MARGIN_M
        self.sweep_outer = np.linalg.norm([half_x, half_y, length+half_z])+PAYLOAD_MOTION_MARGIN_M
        self.view_height = world.home_position[2]-LOWER_BY_M
        self.observe_seconds = max(.48, world.c.latency_ms/1000+6/world.c.fps+.08)
        self.camera_geom = world.model.geom('wrist_camera').id
        wrist_body = world.model.geom_bodyid[self.camera_geom]
        wrist_bodies = (wrist_body, world.model.body_parentid[wrist_body])
        self.camera_collision_geoms = [
            geom for geom in world.robot_geoms if world.model.geom_bodyid[geom] not in wrist_bodies]
        self.reset()

    def reset(self):
        self.phase = 'WAIT'
        self.view_index = None
        self.started_at = None
        self.entered_at = None
        self.settled_at = None
        self.lower_pose = None
        self.joint_goal = None
        self.waypoints = deque()

    def defer_if_waiting(self, time):
        if self.phase == 'WAIT' and self.started_at is not None:
            self.started_at = time

    def command(self, time):
        if self.phase == 'EXHAUSTED':
            return None
        if self.started_at is None:
            self.started_at = time
        if self.phase == 'WAIT':
            if time-self.started_at < self.observe_seconds:
                return None
            # Some installations leave no low arm configuration outside the
            # modeled sweep. Keep the observation pose when no view is feasible.
            if not self.has_clear_view():
                self.phase = 'EXHAUSTED'
                return None
            self.phase = 'LOWER'
            self.entered_at = time
            self.lower_pose = self.lowering_goal()
        if self.phase == 'LOWER':
            q = self.lower(time)
            if self.phase != 'SWEEP':
                return q
        return self.sweep(time)

    def view_pose(self, i):
        x, y, yaw, roll = VIEWPOINTS[i]
        home = self.world.home_position
        return np.r_[home[:2]+[x, y], self.view_height, np.deg2rad(yaw), 0., np.deg2rad(roll)]

    def has_clear_view(self):
        world = self.world
        for i in range(len(VIEWPOINTS)):
            goal = inverse_kinematics(world, self.view_pose(i), world.home, iterations=50)
            if goal is not None and self.clear_path(goal, goal):
                return True
        return False

    def lowering_goal(self):
        world = self.world
        position = world.site('wrist_origin')[0]
        rotation = world.data.xmat[world.model.body('wrist').id].reshape(3, 3)
        # Hold flange orientation while withdrawing. A tilted wrist may need
        # extra room to lower the top of the side-mounted camera enclosure.
        camera = world.model.geom('wrist_camera')
        camera_offset = rotation @ camera.pos
        camera_half_height = np.abs(rotation[2]) @ camera.size
        wrist_top = max(.07, camera_offset[2]+camera_half_height)
        clear_height = self.pivot[2]-self.sweep_outer-wrist_top-.008
        goal = position.copy()
        goal[2] = min(position[2], self.view_height, clear_height)
        yaw = np.arctan2(rotation[1, 0], rotation[0, 0])
        pitch = np.arcsin(np.clip(-rotation[2, 0], -1., 1.))
        roll = np.arctan2(rotation[2, 1], rotation[2, 2])
        return np.r_[goal, yaw, pitch, roll]

    def lower(self, time):
        world = self.world
        position, velocity = world.site('wrist_origin')
        if self.lower_pose[2] < .15 or time-self.entered_at > POSE_TIMEOUT_S:
            self.phase = 'EXHAUSTED'
            return None
        if position[2]-self.lower_pose[2] <= .006 and np.linalg.norm(velocity) < .055:
            self.phase = 'SWEEP'
            return None
        goal = self.lower_pose.copy()
        goal[2] = max(goal[2], position[2]-.035)
        q = inverse_kinematics(world, goal, world.command)
        if q is None or not self.clear_path(world.command, q, check_sweep=False):
            return None
        return self.bounded_command(q)

    def sweep(self, time):
        world = self.world
        q_now = world.data.qpos[world.arm_q]
        if self.joint_goal is not None:
            tolerance = .012 if self.waypoints else .025
            reached = np.max(np.abs(q_now-self.joint_goal)) < tolerance
            if reached and self.waypoints:
                self.joint_goal = self.waypoints.popleft()
                self.entered_at = time
                return self.bounded_command(self.joint_goal)
            if reached and self.settled_at is None:
                self.settled_at = time
            if (time-self.entered_at <= POSE_TIMEOUT_S and
                    (self.settled_at is None or time-self.settled_at < self.observe_seconds)):
                return self.bounded_command(self.joint_goal)
        first = 0 if self.view_index is None else self.view_index+1
        for i in range(first, len(VIEWPOINTS)):
            q = inverse_kinematics(world, self.view_pose(i), q_now, iterations=50)
            if q is None:
                continue
            route = self.safe_route(q_now, q)
            if not route:
                continue
            if (np.max(np.abs(world.command-q_now)) > .025 and
                    not self.clear_path(world.command, route[0])):
                continue
            self.view_index = i
            self.joint_goal = route[0]
            self.waypoints = deque(route[1:])
            self.entered_at = time
            self.settled_at = None
            return self.bounded_command(self.joint_goal)
        self.phase = 'EXHAUSTED'
        return None

    def bounded_command(self, goal):
        now = self.world.command
        delta = goal-now
        # SpatialWorld uses a reference-error gain of ten; cap its requested
        # joint velocity and advance along a single joint-space segment.
        increment = min(MAX_SEARCH_RATE_RAD_S, self.world.c.joint_speed)/10
        return now+delta*min(1., increment/max(np.max(np.abs(delta)), 1e-9))

    def safe_route(self, start, goal, *, check_sweep=True):
        """Use a small wrist twist if the direct low route crosses an arm link."""
        if self.clear_path(start, goal, check_sweep=check_sweep):
            return [goal]
        for twist in (-.22, .22, -.44, .44):
            offset = np.array([0., 0., 0., 0., 0., twist])
            route = [start, start+offset, goal+offset, goal]
            if all(self.clear_path(a, b, check_sweep=check_sweep) for a, b in zip(route, route[1:])):
                return route[1:]
        return []

    def clear_path(self, start, goal, *, check_sweep=True):
        """Sample robot clearance along a short joint-space move.

        Tracking handover can check arm/camera collisions separately, since its
        endpoint can be closer to the observed target than any blind viewpoint.
        """
        world = self.world
        distance = np.max(np.abs(goal-start))
        if distance > 1.5 or np.max(np.abs(goal)) > 6.1:
            return False
        data, model = world.ik_data, world.model
        for fraction in np.linspace(0., 1., max(2, int(np.ceil(distance/.04))+1)):
            data.qpos[world.arm_q] = start+fraction*(goal-start)
            mujoco.mj_fwdPosition(model, data)
            if any(contact.dist <= 0 and
                   contact.geom[0] in world.robot_geoms and contact.geom[1] in world.robot_geoms
                   for contact in data.contact):
                return False
            if any(mujoco.mj_geomDistance(model, data, self.camera_geom, geom,
                                           CAMERA_LINK_CLEARANCE_M, None) < CAMERA_LINK_CLEARANCE_M
                   for geom in self.camera_collision_geoms):
                return False
            if not check_sweep:
                continue
            for geom_id in world.robot_geoms:
                relative = data.geom_xpos[geom_id]-self.pivot
                size = model.geom_size[geom_id]
                if model.geom_type[geom_id] == mujoco.mjtGeom.mjGEOM_CAPSULE:
                    axis = data.geom_xmat[geom_id].reshape(3, 3)[:, 2]
                    edge = np.clip(-relative@axis, -size[1], size[1])
                    r_min = np.linalg.norm(relative+edge*axis)-size[0]
                    r_max = max(np.linalg.norm(relative+size[1]*axis),
                                np.linalg.norm(relative-size[1]*axis))+size[0]
                else:
                    radius = np.linalg.norm(size)
                    centre = np.linalg.norm(relative)
                    r_min, r_max = centre-radius, centre+radius
                if r_min <= self.sweep_outer and r_max >= self.sweep_inner:
                    return False
        return True

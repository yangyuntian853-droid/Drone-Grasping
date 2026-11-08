from collections import deque, Counter
import numpy as np
from .config import Config
from .estimation import Estimator
from .geometry import fk, ik, wrap, wrist_goal, contact_point, up_axis, wrist_camera_pose
from .vision import TagCamera
from .world import World


class Simulation:
    def __new__(cls, config=None):
        if config is not None and config.workspace == 'spatial':
            from .spatial import SpatialSimulation
            return SpatialSimulation(config)
        return super().__new__(cls)

    def __init__(self, config=None):
        self.c = config or Config()
        self.world = World(self.c)
        self.estimator = Estimator(self.c)
        self.camera = TagCamera(self.c.camera_profile)
        self.visibility_counts = Counter()
        self.rng = np.random.default_rng(self.c.seed)
        self.pending = deque()
        self.forecasts = deque()
        self.next_frame = self.next_control = 0.
        self.desired = None
        self.desired_velocity = None
        self.phase = 'WAITING'
        self.reason = '等待有效观测'
        self.plan = None
        self.measurement = None
        self.sealing = 0.
        self.capture_time = None
        self.attempts = 0
        self.frames = self.detected = 0
        self.errors = []
        self.forecast_errors = []
        self.records = []
        self.observations = []
        self.prediction_records = []
        self.trace = deque(maxlen=180)
        self.last_reprojection = None
        self.max_penetration = 0.

    @property
    def time(self):
        return float(self.world.data.time)

    @property
    def done(self):
        return self.time >= self.c.duration-1e-9

    def camera_pose(self, q):
        return wrist_camera_pose(q, self.c.camera_lateral_offset, self.c.camera_up_offset)

    def observe(self):
        t = self.time
        p, _ = self.world.site('target')
        theta = self.world.data.qpos[0]
        self.frames += 1
        hidden = (self.c.occlusion_start <= t < self.c.occlusion_start+self.c.occlusion_duration)
        hidden = hidden or self.rng.random() < self.c.dropout
        noise = self.c.noise_mm/1000
        if self.c.camera_profile == 'd405_wrist':
            # Capture-time robot proprioception. Convert BEFORE enqueuing delay.
            self.camera.set_pose(self.camera_pose(self.world.data.qpos[1:]))
            corners = self.camera.project(p, theta)[0]
            geometry_blocked = self.world.camera_occluded(self.camera.C, np.vstack([corners, corners.mean(axis=0)]))
            hidden = hidden or geometry_blocked
        else:
            geometry_blocked = False
        if self.c.observation == 'image':
            frame = self.camera.render(p, theta, self.rng, noise, hidden)
            result = self.camera.detect(frame, noise)
        else:
            z = p+self.rng.normal(0, noise, 2)
            visible, reason = self.camera.visibility(p, theta)
            self.camera.visibility_reason = 'occluded_or_dropped' if hidden else reason
            result = None if hidden or not visible else (z, np.eye(2)*max(noise, .001)**2, None)
        if geometry_blocked: self.camera.visibility_reason = 'geometry_occlusion'
        self.visibility_counts[self.camera.visibility_reason] += 1
        if result is not None:
            self.detected += 1
            self.pending.append((t+self.c.latency_ms/1000, t, *result))

    def control(self):
        t = self.time
        est = self.estimator
        self.plan = None
        self.desired_velocity = None
        if est.t is None or est.acquisition_count < 4:
            self.phase = 'WAITING'; self.reason = '等待至少 4 帧有效观测'; self.desired = None
            return
        if t-est.t > self.c.max_age:
            self.phase = 'STALE'; self.reason = '观测过期，停止接近'; self.desired = None
            return
        if self.c.controller == 'compensated' and self.compensate(t):
            return
        choices = []
        for horizon in (.12, .18, .25, .35, .5, .7):
            state = est.predict(t+horizon)
            q = ik(wrist_goal(state['p'], state['theta']), state['theta'])
            if q is None or 2*state['sigma'] > self.c.position_tolerance:
                continue
            if self.c.camera_profile == 'd405_wrist' and not self.camera.visible_at_pose(
                    state['p'], state['theta'], self.camera_pose(q)):
                continue
            dq = np.max(np.abs(q-self.world.data.qpos[1:]))
            # Necessary kinematic screen only; no claim of full collision planning.
            if dq > self.c.joint_speed*horizon or dq > .5*self.c.joint_accel*horizon*horizon + np.max(np.abs(self.world.data.qvel[1:]))*horizon:
                continue
            # Prefer slower target motion when several reachable windows exist,
            # reducing the impulse that invalidates free-swing predictions.
            score = .15*horizon + .20*np.linalg.norm(state['v']) + 2*state['sigma']
            choices.append((score, horizon, state, q))
        if choices:
            _, h, state, q = min(choices, key=lambda a: a[0])
            self.plan = {'time': t+h, 'p': contact_point(state['p'], state['theta']).tolist(), 'sigma': state['sigma']}
            self.desired = q
            if self.c.controller == 'tracking':
                # Separate candidate contact time from local servo lookahead.
                now = est.predict(t+self.c.servo_lead)
                q0 = ik(wrist_goal(now['p'], now['theta']), now['theta'])
                if q0 is not None:
                    self.desired = q0
            if self.c.camera_profile == 'd405_wrist':
                # Screen the actual local setpoint too, not just the window pose.
                check = est.predict(t+(self.c.servo_lead if self.c.controller == 'tracking' else h))
                if not self.camera.visible_at_pose(check['p'], check['theta'], self.camera_pose(self.desired)):
                    self.plan = None; self.desired = None
                    self.phase = 'VIEW_HOLD'; self.reason = '目标将离开腕部视野，停止接近'
                    return
            self.phase = 'INTERCEPT'; self.reason = '预测窗口可行，跟踪接近'
        else:
            # Approach a conservative standoff, without authorizing a contact event.
            state = est.predict(t+.12)
            standoff = wrist_goal(state['p'], state['theta'], gap=.14)
            self.desired = ik(standoff, state['theta'])
            self.phase = 'APPROACH'; self.reason = '尚无可行窗口，跟踪预备位置'

    def compensate(self, t):
        """Local position/velocity tracking using vision and robot feedback only."""
        state = self.estimator.predict(t+self.c.compensation_lead)
        tool, _ = self.world.site('tool')
        contact = contact_point(state['p'], state['theta'])
        if (np.linalg.norm(tool-contact) > self.c.compensation_radius
                or 2*state['sigma'] > self.c.position_tolerance):
            return False
        q = ik(wrist_goal(state['p'], state['theta']), state['theta'])
        later = self.estimator.predict(t+self.c.compensation_lead+.01)
        next_q = ik(wrist_goal(later['p'], later['theta']), later['theta'])
        if q is None or next_q is None:
            return False
        velocity = wrap(next_q-q)/.01
        if np.max(np.abs(velocity)) > self.c.joint_speed:
            return False
        if self.c.camera_profile == 'd405_wrist' and not self.camera.visible_at_pose(
                state['p'], state['theta'], self.camera_pose(q)):
            return False
        self.desired = q
        self.desired_velocity = velocity
        self.plan = {'time': t+self.c.compensation_lead,
                     'p': contact.tolist(), 'sigma': state['sigma']}
        self.phase = 'COMPENSATE'
        self.reason = '近距离视觉位置修正与关节速度前馈'
        return True

    def step(self):
        if self.done:
            return
        t = self.time
        new_frame = t+1e-9 >= self.next_frame
        if new_frame:
            self.observe()
            self.next_frame += 1/self.c.fps
        while self.pending and self.pending[0][0] <= t+1e-9:
            _, capture_t, p, R, reproj = self.pending.popleft()
            accepted = self.estimator.update(capture_t, p, R)
            self.observations.append({'t_capture': capture_t, 't_delivery': t,
                'x_m': p[0], 'z_m': p[1], 'variance_x': R[0, 0], 'variance_z': R[1, 1],
                'reprojection_px': reproj, 'accepted': accepted})
            if accepted:
                self.measurement = p.tolist()
                self.last_reprojection = reproj
        if t+1e-9 >= self.next_control:
            self.control(); self.next_control = t+.02
        if self.desired_velocity is None:
            self.world.step(self.desired)
        else:
            self.world.step(self.desired, self.desired_velocity)
        t = self.time
        target, tv = self.world.site('target')
        pad, pv = self.world.site('contact_target')
        tool, uv = self.world.site('tool')
        contacts = self.world.contacts()
        penetration = max([0.] + [-c['distance_m'] for c in contacts])
        self.max_penetration = max(self.max_penetration, self.world.step_max_penetration)
        while self.forecasts and self.forecasts[0][0] <= t+1e-9:
            due, prediction = self.forecasts.popleft()
            e = float(np.linalg.norm(prediction-target))
            self.forecast_errors.append(e)
            self.prediction_records.append({'t_issued': due-self.c.horizon,
                't_target': due, 't_evaluated': t, 'prediction_x': prediction[0],
                'prediction_z': prediction[1], 'truth_x': target[0], 'truth_z': target[1], 'error_m': e})
        state = self.estimator.predict(t)
        age = None if self.estimator.t is None else t-self.estimator.t
        error = float(np.linalg.norm(tool-pad))
        speed = float(np.linalg.norm(uv-pv))
        normal_gap = float((pad-tool)@up_axis(self.world.data.qpos[0]))
        angle = abs(float(wrap(np.sum(self.world.data.qpos[1:])-self.world.data.qpos[0])))
        fresh = age is not None and age <= self.c.max_age
        # Simulator truth is an independent evaluator, NOT the controller input.
        qualifies = (fresh and self.plan is not None and error < self.c.position_tolerance
                     and -.002 <= normal_gap <= .006 and penetration <= .002
                     and speed < self.c.speed_tolerance and angle < np.deg2rad(self.c.angle_tolerance_deg))
        if qualifies:
            if self.sealing == 0:
                self.attempts += 1
            self.sealing += self.c.dt
            if self.sealing+1e-9 >= self.c.seal_time and self.capture_time is None:
                self.capture_time = t
        else:
            self.sealing = 0.
        if new_frame:
            estimate_error = None
            if state is not None and fresh and t > 1.:
                estimate_error = float(np.linalg.norm(state['p']-target))
                self.errors.append(estimate_error)
                self.forecasts.append((t+self.c.horizon, self.estimator.predict(t+self.c.horizon)['p']))
            self.trace.append(target.tolist())
            self.records.append({'t': t, 'target_x': target[0], 'target_z': target[1],
                'tool_x': tool[0], 'tool_z': tool[1], 'tracking_error_m': error,
                'pad_x': pad[0], 'pad_z': pad[1], 'normal_gap_m': normal_gap,
                'penetration_m': penetration,
                'relative_speed_mps': speed, 'normal_error_deg': np.rad2deg(angle),
                'state_age_s': age, 'estimate_error_m': estimate_error,
                'phase': self.phase, 'window_available': self.plan is not None,
                'capture_condition_met': self.capture_time is not None})

    def advance(self, seconds=1/30):
        end = min(self.time+seconds, self.c.duration)
        while self.time < end-1e-9:
            self.step()
        return self.snapshot()

    def summary(self):
        def rmse(values):
            return float(np.sqrt(np.mean(np.square(values))))*1000 if values else None
        return {'config': self.c.dict(), 'frames': self.frames, 'detections': self.detected,
                'camera_visibility': dict(self.visibility_counts),
                'robot_model': 'generic_planar_3dof_NOT_AUBO_i16',
                'detection_rate': self.detected/self.frames if self.frames else 0,
                'accepted': self.estimator.accepted, 'rejected': self.estimator.rejected,
                'motion_recoveries': self.estimator.recoveries,
                'estimate_rmse_mm': rmse(self.errors),
                'forecast_rmse_mm': rmse(self.forecast_errors),
                'forecast_p95_mm': float(np.percentile(self.forecast_errors, 95))*1000 if self.forecast_errors else None,
                'forecast_samples': len(self.forecast_errors),
                'eligible_estimate_samples': len(self.errors),
                'capture_condition_met': self.capture_time is not None,
                'first_capture_time_s': self.capture_time, 'contact_attempts': self.attempts,
                'max_penetration_mm': self.max_penetration*1000,
                'interpretation': 'Rigid-body collisions enabled; contact-window event only, no vacuum or load transfer model.'}

    def snapshot(self):
        target, tv = self.world.site('target'); tool, uv = self.world.site('tool')
        pad, pv = self.world.site('contact_target')
        wrist, _ = self.world.site('wrist_origin')
        state = self.estimator.predict(self.time)
        q = self.world.data.qpos[1:].copy()
        elbow, _ = fk(q)
        prediction = [] if state is None else [self.estimator.predict(self.time+h)['p'].tolist() for h in np.linspace(0, .6, 16)]
        estimate = None if state is None else {
            't_capture': self.estimator.t, 't_state': self.time,
            'frame_id': 'robot_base_xz', 'p_m': state['p'].tolist(),
            'v_mps': state['v'].tolist(), 'theta_rad': state['theta'],
            'position_covariance_m2': state['cov'].tolist(),
            'valid': self.time-self.estimator.t <= self.c.max_age}
        return {'scene_geometry': self.world.scene_geometry(), 't': self.time, 'done': self.done, 'phase': self.phase, 'reason': self.reason,
                'camera_profile': self.c.camera_profile,
                'camera_visibility': self.camera.visibility_reason,
                'estimate': estimate,
                'target': target.tolist(), 'tool': tool.tolist(), 'elbow': elbow.tolist(),
                'pad': pad.tolist(), 'wrist': wrist.tolist(),
                'theta': float(self.world.data.qpos[0]), 'tool_theta': float(np.sum(q)),
                'measurement': self.measurement, 'prediction': prediction, 'trace': list(self.trace),
                'plan': self.plan, 'age_ms': None if self.estimator.t is None else (self.time-self.estimator.t)*1000,
                'sigma_mm': None if state is None else state['sigma']*1000,
                'tracking_mm': float(np.linalg.norm(tool-pad))*1000,
                'relative_speed': float(np.linalg.norm(uv-pv)),
                'seal_progress': min(1., self.sealing/self.c.seal_time),
                'capture_time': self.capture_time, 'reprojection_px': self.last_reprojection,
                'config': self.c.dict(), 'summary': self.summary()}

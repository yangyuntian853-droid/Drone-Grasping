"""XYZ visual tracking and contact-gated vacuum on an AUBO i16 research model."""
from collections import deque
import cv2
import mujoco
import numpy as np
from .vision import TagCamera
from .world import World
from .aubo import JOINTS, KP, KV, SPEED_LIMITS, robot_xml, actuators_xml, inverse_kinematics


class SpatialEstimator:
    def __init__(self, config):
        self.c = config
        self.samples = deque(maxlen=max(12, int(config.fps*1.5)))
        self.t = None
        self.accepted = self.rejected = 0
        self.rotation = np.eye(3)
        self.angular_velocity = np.zeros(3)
        self.frequency = 0.
        self.amplitude = np.zeros(3)
        self.coefficients = None
        self.filter_state = None
        self.filter_cov = None

    def update(self, timestamp, position, covariance, rotation):
        p, R, rotation = np.asarray(position), np.asarray(covariance), np.asarray(rotation)
        if (p.shape != (3,) or R.shape != (3, 3) or rotation.shape != (3, 3)
                or not np.isfinite(timestamp) or not np.isfinite(p).all()
                or not np.isfinite(R).all() or np.linalg.eigvalsh(R).min() <= 0
                or not np.isfinite(rotation).all()
                or not np.allclose(rotation.T@rotation, np.eye(3), atol=1e-5)
                or np.linalg.det(rotation) < .99
                or (self.t is not None and timestamp <= self.t)):
            self.rejected += 1
            return False
        if self.t is not None and timestamp-self.t > self.c.max_age:
            self.samples.clear()
            self.filter_state = None
            self.angular_velocity[:] = 0
        if self.samples:
            elapsed = timestamp-self.t
            if np.linalg.norm(p-self.samples[-1][1]) > 3*elapsed+.03:
                self.rejected += 1
                return False
        self.update_filter(timestamp,p,R)
        if self.t is not None and self.samples:
            delta, _ = cv2.Rodrigues(rotation@self.rotation.T)
            observed = delta[:,0]/(timestamp-self.t)
            observed *= min(1., 3./max(np.linalg.norm(observed), 1e-9))
            self.angular_velocity = .7*self.angular_velocity+.3*observed
        self.t = timestamp
        self.rotation = rotation.copy()
        self.samples.append((timestamp, p.copy(), float(np.trace(R)/3)))
        self.accepted += 1
        self.fit()
        return True

    def fit(self):
        times = np.array([s[0]-self.t for s in self.samples])
        values = np.array([s[1] for s in self.samples])
        self.frequency = 0.
        self.amplitude = np.zeros(3)
        degree = min(4, len(times)-1)
        design = np.column_stack([times**i for i in range(degree+1)])
        self.coefficients = np.linalg.lstsq(design, values, rcond=None)[0]
        self.degree = degree
        residual = values-design@self.coefficients
        self.variance = max(np.mean(residual**2), np.mean([s[2] for s in self.samples]))
        # A full second and at least two cycles are needed before declaring vibration.
        if len(times) < 24 or times[-1]-times[0] < .75:
            self.fit_trend(times, values)
            return
        best_error = np.mean(residual**2)
        for frequency in np.arange(2., min(8., self.c.fps*.4)+.01, .5):
            if frequency*(times[-1]-times[0]) < 2.5:
                continue
            phase = 2*np.pi*frequency*times
            candidate = np.column_stack([design, np.sin(phase), np.cos(phase)])
            coefficients = np.linalg.lstsq(candidate, values, rcond=None)[0]
            amplitude = np.linalg.norm(coefficients[-2:], axis=0)
            error = np.mean((values-candidate@coefficients)**2)
            if (error < best_error*.3 and np.max(amplitude) < .008
                    and np.max(amplitude) > 2*np.sqrt(np.mean([s[2] for s in self.samples]))):
                self.frequency = frequency
                self.amplitude = amplitude
                self.coefficients = coefficients
                best_error = error
        self.variance = max(best_error, np.mean([s[2] for s in self.samples]))

        if not self.frequency:
            self.fit_trend(times, values)

    def fit_trend(self, times, values):
        # Local curvature predicts the swing; long windows smear its phase.
        keep = times >= -.3
        degree = min(2, int(np.sum(keep))-1)
        design = np.column_stack([times[keep]**i for i in range(degree+1)])
        self.coefficients = np.linalg.lstsq(design, values[keep], rcond=None)[0]
        self.degree = degree
        self.variance = max(np.mean((values[keep]-design@self.coefficients)**2),
                            np.mean([s[2] for s in self.samples]))

    def propagate_filter(self, state, covariance, duration):
        state, covariance = state.copy(), covariance.copy()
        pivot = np.array([0.,0.,1.7])
        def dynamics(x):
            r=x[:3]-pivot; v=x[3:]; radius2=max(r@r,.01)
            gravity=np.array([0.,0.,-9.81])
            acceleration=gravity-r*((r@gravity+v@v)/radius2)-.05/(.3*self.c.length**2+.001)*v
            return np.r_[v,acceleration]
        steps=max(1,int(np.ceil(duration/.02))); dt=duration/steps
        for _ in range(steps):
            f=dynamics(state)
            J=np.column_stack([(dynamics(state+np.eye(6)[i]*1e-5)-f)/1e-5 for i in range(6)])
            F=np.eye(6)+J*dt
            k2=dynamics(state+dt*f/2); k3=dynamics(state+dt*k2/2); k4=dynamics(state+dt*k3)
            state += dt*(f+2*k2+2*k3+k4)/6
            Q=np.kron(np.array([[dt**3/3,dt**2/2],[dt**2/2,dt]]),np.eye(3))*.005
            covariance=F@covariance@F.T+Q
        return state,(covariance+covariance.T)/2

    def update_filter(self,t,p,R):
        if self.filter_state is None:
            self.filter_state=np.r_[p,np.zeros(3)]
            self.filter_cov=np.diag([*np.diag(R),1.,1.,1.])
            return
        x,P=self.propagate_filter(self.filter_state,self.filter_cov,t-self.t)
        S=P[:3,:3]+R
        K=np.linalg.solve(S,P[:3,:]).T
        self.filter_state=x+K@(p-x[:3])
        H=np.eye(3,6); A=np.eye(6)-K@H
        self.filter_cov=A@P@A.T+K@R@K.T

    def predict(self, timestamp):
        if self.t is None:
            return None
        dt = max(0., timestamp-self.t)
        if not self.frequency and abs(np.linalg.norm(self.filter_state[:3]-[0,0,1.7])-self.c.length) < .025:
            x,P=self.propagate_filter(self.filter_state,self.filter_cov,dt)
            normal=self.rotation[:,2]
            next_normal=np.array([0.,0.,1.7])-x[:3]; next_normal/=np.linalg.norm(next_normal)
            axis=np.cross(normal,next_normal)
            angle=np.arctan2(np.linalg.norm(axis),normal@next_normal)
            turn=cv2.Rodrigues(axis/max(np.linalg.norm(axis),1e-9)*angle)[0]
            return dict(p=x[:3],v=x[3:],rotation=turn@self.rotation,
                        sigma=float(np.sqrt(np.linalg.eigvalsh(P[:3,:3]).max())),cov=P[:3,:3])
        basis = [dt**i for i in range(self.degree+1)]
        derivative = [0.] + [i*dt**(i-1) for i in range(1, self.degree+1)]
        if self.frequency:
            w = 2*np.pi*self.frequency
            basis += [np.sin(w*dt), np.cos(w*dt)]
            derivative += [w*np.cos(w*dt), -w*np.sin(w*dt)]
        p = np.array(basis)@self.coefficients
        v = np.array(derivative)@self.coefficients
        sigma = np.sqrt(self.variance)*(1+4*dt)+.1*dt*dt
        turn, _ = cv2.Rodrigues(self.angular_velocity*min(dt,.2))
        return dict(p=p, v=v, rotation=turn@self.rotation, sigma=sigma,
                    cov=np.eye(3)*sigma*sigma)


class SpatialWorld:
    # Render serialization and geometric ray tests use the same MuJoCo representation.
    scene_geometry = World.scene_geometry
    contacts = World.contacts
    camera_occluded = World.camera_occluded

    def __init__(self, c):
        self.c = c
        tool_xml = f'''                    <geom name="stem" type="cylinder" pos="0 0 .025" size=".012 .025" mass=".05" rgba=".3 .6 .7 1"/>
                    <geom name="cup" type="cylinder" pos="0 0 .052" size=".03 .008" mass=".04" rgba=".2 .85 .7 1"/>
                    <geom name="wrist_camera" type="box" pos="0 {c.camera_lateral_offset} {c.camera_up_offset}" size=".021 .012 .021" mass=".06" rgba=".2 .3 .8 1"/>
                    <site name="tool" pos="0 0 .06"/>
                    <site name="wrist_origin"/>
'''
        self.model = mujoco.MjModel.from_xml_string(f'''<mujoco model="AUBO i16 research model"><compiler angle="radian"/>
        <option timestep="{c.dt/10}" gravity="0 0 -9.81" integrator="implicitfast"/>
        <default><geom solref=".001 1" solimp=".99 .999 .001" friction=".7 .01 .001"/>
        <joint damping="1"/></default><worldbody>
        <light pos="0 -2 4"/><camera name="overview" pos="1.6 -3 1.9" xyaxes=".882 .471 0 -.134 .25 .959"/>
        <geom type="plane" size="3 3 .1" rgba=".12 .16 .2 1"/>
        <body name="pendulum" pos="0 0 1.7">
          <joint name="swing" type="ball" damping=".05"/>
          <geom name="rod" type="capsule" fromto="0 0 0 0 0 {-c.length}" size=".004" mass=".002" rgba=".6 .7 .75 1"/>
          <body name="payload_body" pos="0 0 {-c.length}">
            <joint name="vx" type="slide" axis="1 0 0" stiffness="1000" damping="3"/>
            <joint name="vy" type="slide" axis="0 1 0" stiffness="1000" damping="3"/>
            <joint name="vz" type="slide" axis="0 0 1" stiffness="1000" damping="3"/>
            <geom name="payload" type="box" size=".065 .025 .065" mass=".3" rgba=".95 .65 .2 1"/>
            <site name="target"/><site name="pad" pos="0 0 -.065"/>
          </body>
        </body>
        {robot_xml(tool_xml)}
        </worldbody><equality><weld name="suction" body1="wrist" body2="payload_body" active="false" solref=".01 1"/></equality><actuator>
        {actuators_xml()}
        </actuator></mujoco>''')
        self.data = mujoco.MjData(self.model)
        self.data.qvel[:3] = c.initial_speed*np.array([.6,-.8,.2])
        angle = np.deg2rad(c.amplitude_deg)
        axis = np.array([.6, -.8, 0.])
        self.data.qpos[:4] = np.r_[np.cos(angle/2), axis*np.sin(angle/2)]
        self.arm_q = np.array([self.model.joint(j).qposadr[0] for j in JOINTS])
        self.arm_v = np.array([self.model.joint(j).dofadr[0] for j in JOINTS])
        self.ik_data = mujoco.MjData(self.model)
        home_height = round(1.7-c.length-.25, 9)
        home = np.array([0.,0.,home_height,0.,0.,0.])
        rng = np.random.default_rng(13)
        for seed in [np.zeros(6)] + list(rng.uniform(-2,2,(20,6))):
            q = inverse_kinematics(self,home,seed,100)
            if q is not None:
                self.data.qpos[self.arm_q] = q
                break
        else:
            raise ValueError('Cannot initialize i16 observation pose')
        self.command = self.data.qpos[self.arm_q].copy()
        self.home = self.command.copy()
        self.command_velocity = np.zeros(6)
        self.data.ctrl[:] = self.command
        self.step_max_penetration = 0.
        self.peak_joint_speed = np.zeros(6)
        self.peak_actuator_torque = np.zeros(6)
        mujoco.mj_forward(self.model, self.data)

    def attach(self):
        """Initialize the physical seal at the measured contact configuration."""
        wrist = self.model.body('wrist').id
        payload = self.model.body('payload_body').id
        rotation = self.data.xmat[wrist].reshape(3,3)
        relative_position = rotation.T@(self.data.xpos[payload]-self.data.xpos[wrist])
        relative_rotation = rotation.T@self.data.xmat[payload].reshape(3,3)
        quaternion = np.zeros(4)
        mujoco.mju_mat2Quat(quaternion, relative_rotation.ravel())
        self.model.eq_data[0,3:10] = np.r_[relative_position,quaternion]
        self.data.eq_active[0] = True

    def suction_load(self):
        rows = (self.data.efc_type == mujoco.mjtConstraint.mjCNSTR_EQUALITY) & (self.data.efc_id == 0)
        force = self.data.efc_force[rows]
        return float(np.linalg.norm(force[:3])), float(np.linalg.norm(force[3:]))

    def site(self, name):
        i = self.model.site(name).id
        jac = np.zeros((3, self.model.nv)); angular = np.zeros_like(jac)
        mujoco.mj_jacSite(self.model, self.data, jac, angular, i)
        return self.data.site_xpos[i].copy(), jac@self.data.qvel

    def target_rotation(self):
        return self.data.xmat[self.model.body('payload_body').id].reshape(3, 3).copy()

    def camera_pose(self):
        R = self.data.xmat[self.model.body('wrist').id].reshape(3, 3)
        T = np.eye(4)
        T[:3, :3] = R@np.array([[1, 0, 0], [0, 0, 1], [0, -1, 0]])
        T[:3, 3] = self.site('wrist_origin')[0]+R@np.array([0, self.c.camera_lateral_offset, self.c.camera_up_offset])
        return T

    def step(self, desired, velocity):
        if desired is None:
            desired = self.command.copy(); velocity = np.zeros(6)
        speed_limit = np.minimum(self.c.joint_speed, SPEED_LIMITS)
        dv = np.clip(10*(desired-self.command)+velocity, -speed_limit, speed_limit)
        self.command_velocity += np.clip(dv-self.command_velocity, -self.c.joint_accel*self.c.dt, self.c.joint_accel*self.c.dt)
        self.command += self.command_velocity*self.c.dt
        self.command = np.clip(self.command,-6.1,6.1)
        # Position actuator velocity feedforward cancels its viscous lag.
        self.data.ctrl[:] = self.command+(KV/KP)*self.command_velocity
        self.step_max_penetration = 0.
        for _ in range(10):
            t = self.data.time
            self.data.qfrc_applied[:] = 0
            phase = 2*np.pi*self.c.disturbance_hz*t
            if self.c.motion_profile in {'driven','mixed'}:
                torque = np.array([np.sin(phase), np.cos(.7*phase), .2*np.sin(1.3*phase)])
                if self.c.motion_profile == 'mixed':
                    torque += .35*np.sin(2.7*phase+np.array([0,.7,1.4]))
                self.data.qfrc_applied[:3] = self.c.disturbance_nm*torque
            elif self.c.motion_profile == 'impulse' and 2 <= t < 2.1:
                self.data.qfrc_applied[:3] = self.c.disturbance_nm*np.array([.6,-.8,.2])
            for axis, joint in enumerate(['vx','vy','vz']):
                index = self.model.joint(joint).dofadr[0]
                self.data.qfrc_applied[index] = self.c.vibration_force*np.sin(2*np.pi*self.c.vibration_hz*t+axis)
            mujoco.mj_step(self.model, self.data)
            mujoco.mj_forward(self.model, self.data)
            self.peak_joint_speed = np.maximum(self.peak_joint_speed, np.abs(self.data.qvel[self.arm_v]))
            self.peak_actuator_torque = np.maximum(self.peak_actuator_torque, np.abs(self.data.actuator_force))
            self.step_max_penetration = max(self.step_max_penetration, max([0.] + [-float(c.dist) for c in self.data.contact]))


def pose_command(state, gap):
    normal = state['rotation'][:, 2]
    # A circular cup needs normal alignment. Keep its twist stable for the wrist camera.
    x_axis = np.array([1.,0.,0.])-normal*normal[0]
    x_axis /= np.linalg.norm(x_axis)
    R = np.column_stack([x_axis,np.cross(normal,x_axis),normal])
    wrist = state['p']-R[:, 2]*(.065+.06+gap)
    pitch = np.arcsin(np.clip(-R[2, 0], -1, 1))
    roll = np.arctan2(R[2, 1], R[2, 2])
    yaw = np.arctan2(R[1, 0], R[0, 0])
    return np.r_[wrist, yaw, pitch, roll]


class SpatialSimulation:
    def __init__(self, config):
        self.c = config
        self.world = SpatialWorld(config)
        self.camera = TagCamera(config.camera_profile, spatial=True, pixel_noise_px=config.pixel_noise_px)
        self.estimator = SpatialEstimator(config)
        self.rng = np.random.default_rng(config.seed)
        self.pending = deque()
        self.trace = deque(maxlen=180)
        self.records = []; self.observations = []; self.prediction_records = []
        self.next_frame = self.next_control = 0.
        self.desired = None; self.velocity = np.zeros(6)
        self.frames = self.detected = 0
        self.phase = 'WAITING'; self.reason = '等待 XYZ 视觉观测'
        self.plan = None; self.measurement = None
        self.vacuum_on = False; self.pressure_kpa = 0.
        self.ready_time = self.sealing = 0.
        self.capture_time = None
        self.max_penetration = 0.
        self.approach_gap = .08
        self.attached = False
        self.hold_command = None
        self.hold_duration = 0.
        self.max_hold_duration = 0.
        self.seal_losses = 0
        self.max_suction_force = 0.
        self.forecasts = deque()
        self.completed_hold_success = False

    @property
    def time(self):
        return float(self.world.data.time)

    @property
    def done(self):
        return self.time >= self.c.duration-1e-9

    def observe(self):
        t = self.time
        p = self.world.site('target')[0]
        R = self.world.target_rotation()
        if self.c.camera_profile == 'd405_wrist':
            self.camera.set_pose(self.world.camera_pose())
        hidden = self.rng.random() < self.c.dropout or self.c.occlusion_start <= t < self.c.occlusion_start+self.c.occlusion_duration
        corners = self.camera.project(p, R)[0]
        hidden = hidden or self.world.camera_occluded(self.camera.C, corners)
        frame = self.camera.render(p, R, self.rng, self.c.noise_mm/1000, hidden)
        # Even spatial testing uses the image detector for orientation.
        result = self.camera.detect(frame, self.c.noise_mm/1000)
        self.frames += 1
        if result is not None:
            position, covariance, rotation, error = result
            self.pending.append((t+self.c.latency_ms/1000, t, position, covariance, rotation))
            self.detected += 1

    def control(self):
        self.plan = None; self.velocity = np.zeros(6); self.desired = None
        if self.done:
            self.vacuum_on = False
            return
        if self.attached:
            self.desired = self.hold_command.copy()
            self.vacuum_on = True
            self.phase = 'HOLD'
            self.reason = '负压已确认，六轴减速保持吸附姿态'
            return
        state = self.estimator.predict(self.time+.025)
        fresh = self.estimator.t is not None and self.time-self.estimator.t <= self.c.max_age
        if not fresh or len(self.estimator.samples) < 6:
            self.vacuum_on = False; self.ready_time = 0.
            self.desired = self.world.home.copy()
            self.approach_gap = .08
            self.phase = 'WAITING'; self.reason = '返回观察姿态重新捕获目标，吸盘关闭'
            return
        if 2*state['sigma'] > self.c.position_tolerance:
            self.vacuum_on = False; self.ready_time = 0.
            self.phase = 'UNCERTAIN'; self.reason = '空间预测误差超限，等待稳定观测'
            return
        forecast = self.estimator.predict(self.time+self.c.horizon)
        self.forecasts.append((self.time, self.time+self.c.horizon, forecast['p'].copy()))
        tool, tool_velocity = self.world.site('tool')
        tool_R = self.world.data.xmat[self.world.model.body('wrist').id].reshape(3, 3)
        normal = state['rotation'][:, 2]
        contact = state['p']-.065*normal
        displacement = contact-tool
        tangent_error = np.linalg.norm(displacement-normal*(displacement@normal))
        later = self.estimator.predict(self.time+.025+.01)
        contact_velocity = (later['p']-.065*later['rotation'][:,2]-contact)/.01
        speed_error = np.linalg.norm(tool_velocity-contact_velocity)
        alignment = float(tool_R[:, 2]@normal)
        synchronized = tangent_error < .015 and speed_error < .18 and alignment > np.cos(np.deg2rad(8))
        if synchronized:
            self.approach_gap = max(.001,self.approach_gap-.0016)
        elif tangent_error > .035 or speed_error > .35:
            self.approach_gap = min(.08,self.approach_gap+.004)
        command = pose_command(state, self.approach_gap)
        if (np.any(command[:3] < [-1, -1, .2]) or np.any(command[:3] > [1, 1, 1.5])
                or abs(command[4]) > 1.3):
            self.vacuum_on = False; self.ready_time = 0.
            self.phase = 'UNREACHABLE'; self.reason = '目标超出当前安装工作空间'
            return
        q = inverse_kinematics(self.world,command,self.world.command)
        q_next = None if q is None else inverse_kinematics(self.world,pose_command(later,self.approach_gap),q)
        if q is None or q_next is None:
            self.vacuum_on = False
            self.ready_time = 0.
            self.phase = 'UNREACHABLE'; self.reason = '六轴 IK 尚未收敛，保持观察姿态'
            return
        self.velocity = (q_next-q)/.01
        self.desired = q
        self.plan = dict(time=self.time+.025, p=contact.tolist(), sigma=state['sigma'])
        self.phase = 'COMPENSATE'
        self.reason = '同步目标速度后沿法向接近' if self.approach_gap > .005 else 'XYZ 预测跟踪与振动补偿'
        # Valve command uses vision plus robot proprioception, not target truth.
        ready = (np.linalg.norm(tool-contact) < .012
                 and speed_error < .15
                 and alignment > np.cos(np.deg2rad(8))
                 and 2*state['sigma'] < .015
                 and np.max(self.estimator.amplitude) < .008)
        self.ready_time = self.ready_time+.02 if ready else 0.
        if not ready:
            self.vacuum_on = False
        elif self.ready_time >= .06:
            self.vacuum_on = True
            self.phase = 'VACUUM_ON'; self.reason = '抓取门限持续满足，已启动模拟吸盘'

    def step(self):
        if self.done: return
        if self.time+1e-9 >= self.next_frame:
            self.observe(); self.next_frame += 1/self.c.fps
        while self.pending and self.pending[0][0] <= self.time+1e-9:
            _, t, p, cov, R = self.pending.popleft()
            accepted = self.estimator.update(t, p, cov, R)
            self.observations.append(dict(t_capture=t, x=p[0], y=p[1], z=p[2], accepted=accepted))
            if accepted: self.measurement = p.tolist()
        if self.time+1e-9 >= self.next_control:
            self.control(); self.next_control = self.time+.02
        self.world.step(self.desired, self.velocity)
        while self.forecasts and self.forecasts[0][1] <= self.time+1e-9:
            issued, due, predicted = self.forecasts.popleft()
            if not self.attached:
                truth = self.world.site('target')[0]
                self.prediction_records.append(dict(
                    t_issued=issued, t_due=due, error_m=float(np.linalg.norm(predicted-truth))))
        self.max_penetration = max(self.max_penetration, self.world.step_max_penetration)
        tool, tool_v = self.world.site('tool')
        pad, pad_v = self.world.site('pad')
        error = float(np.linalg.norm(tool-pad))
        # Synthetic pressure sensor. A seal is evaluated independently of valve intent.
        normal = self.world.target_rotation()[:, 2]
        gap = float((pad-tool)@normal)
        tangent_error = np.linalg.norm((pad-tool)-gap*normal)
        tool_normal = self.world.data.xmat[self.world.model.body('wrist').id].reshape(3,3)[:,2]
        sealed = (self.vacuum_on and -.002 <= gap <= .004 and tangent_error < .02
                  and tool_normal@normal > np.cos(np.deg2rad(8))
                  and self.world.step_max_penetration <= .002
                  and np.linalg.norm(tool_v-pad_v) < .15)
        target_pressure = -60. if sealed else 0.
        self.pressure_kpa += (target_pressure-self.pressure_kpa)*(1-np.exp(-self.c.dt/.08))
        self.sealing = self.sealing+self.c.dt if sealed and self.pressure_kpa < -40 else 0.
        if self.sealing >= self.c.seal_time and not self.attached:
            if self.capture_time is None:
                self.capture_time = self.time
            self.world.attach()
            self.attached = True
            self.hold_command = self.world.command.copy()
        if self.attached:
            force, torque = self.world.suction_load()
            self.max_suction_force = max(self.max_suction_force,force)
            # Half of nominal pressure x cup area is available in this simplified seal.
            capacity = max(0.,-self.pressure_kpa)*1000*np.pi*.03**2*.5
            if not self.vacuum_on or self.pressure_kpa > -30 or force > capacity or torque > capacity*.03:
                self.world.data.eq_active[0] = False
                self.attached = False
                self.seal_losses += 1
                self.hold_duration = 0.
                self.sealing = 0.
            else:
                self.hold_duration += self.c.dt
                self.max_hold_duration = max(self.max_hold_duration,self.hold_duration)
        self.trace.append(self.world.site('target')[0].tolist())
        self.records.append(dict(t=self.time, target_x=self.trace[-1][0], target_y=self.trace[-1][1], target_z=self.trace[-1][2],
            tracking_error_m=error, relative_speed_mps=float(np.linalg.norm(tool_v-pad_v)),
            vacuum_command=dict(enabled=self.vacuum_on, mode='simulation', device='external_plc', hardware_connected=False),
            vacuum_on=self.vacuum_on, pressure_kpa=self.pressure_kpa, attached=self.attached, hold_duration_s=self.hold_duration, phase=self.phase))
        if self.done:
            self.vacuum_on = False
            self.completed_hold_success = self.attached and self.hold_duration >= 1.
            self.attached = False
            self.world.data.eq_active[0] = False
            self.phase = 'COMPLETE'; self.reason = '空间实验结束，模拟吸盘已关闭'

    def advance(self, seconds=1/30):
        end = min(self.time+seconds, self.c.duration)
        while self.time < end-1e-9: self.step()
        return self.snapshot()

    def summary(self):
        return dict(config=self.c.dict(), robot_model='AUBO_i16_source_kinematics_primitive_collision',
            frames=self.frames, detections=self.detected, detection_rate=self.detected/max(1,self.frames),
            accepted=self.estimator.accepted, rejected=self.estimator.rejected,
            forecast_rmse_mm=(1000*float(np.sqrt(np.mean([r['error_m']**2 for r in self.prediction_records])))
                              if self.prediction_records else None),
            forecast_samples=len(self.prediction_records), capture_condition_met=self.capture_time is not None,
            first_capture_time_s=self.capture_time, max_penetration_mm=1000*self.max_penetration,
            hold_success=self.completed_hold_success or (self.attached and self.hold_duration >= 1.), hold_duration_s=self.hold_duration,
            max_hold_duration_s=self.max_hold_duration, seal_losses=self.seal_losses, max_suction_force_n=self.max_suction_force,
            peak_joint_speed_rad_s=self.world.peak_joint_speed.tolist(),
            peak_actuator_torque_nm=self.world.peak_actuator_torque.tolist(),
            vacuum_output='simulated', interpretation='Synthetic RGB-D, seal pressure and force-limited weld; no hardware validation')

    def snapshot(self):
        target = self.world.site('target')[0]; tool, tv = self.world.site('tool')
        pad, pv = self.world.site('pad'); wrist = self.world.site('wrist_origin')[0]
        state = self.estimator.predict(self.time)
        prediction = [] if state is None else [self.estimator.predict(self.time+h)['p'].tolist() for h in np.linspace(0,.2,12)]
        xz = lambda p: np.asarray(p)[[0,2]].tolist()
        return dict(t=self.time, done=self.done, config=self.c.dict(), summary=self.summary(),
            phase=self.phase, reason=self.reason, scene_geometry=self.world.scene_geometry(),
            target=xz(target), tool=xz(tool), pad=xz(pad), wrist=xz(wrist), elbow=xz(wrist),
            target_xyz=target.tolist(), tool_xyz=tool.tolist(), measurement_xyz=self.measurement,
            prediction_xyz=prediction, trace_xyz=list(self.trace),
            prediction=[xz(p) for p in prediction], trace=[xz(p) for p in self.trace],
            measurement=None if self.measurement is None else xz(self.measurement),
            plan=None if self.plan is None else dict(self.plan,p=xz(self.plan['p'])), plan_xyz=self.plan,
            theta=0., tool_theta=0., tracking_mm=1000*float(np.linalg.norm(tool-pad)),
            relative_speed=float(np.linalg.norm(tv-pv)),
            age_ms=None if self.estimator.t is None else (self.time-self.estimator.t)*1000,
            estimate=None if state is None else dict(p_m=state['p'].tolist(), v_mps=state['v'].tolist(),
                rotation_matrix=state['rotation'].tolist(), angular_velocity_rad_s=self.estimator.angular_velocity.tolist(), position_covariance_m2=state['cov'].tolist(), frame_id='world_xyz',t_capture=self.estimator.t),
            vacuum_command=dict(enabled=self.vacuum_on, mode='simulation', device='external_plc', hardware_connected=False),
            vacuum_on=self.vacuum_on, pressure_kpa=self.pressure_kpa, attached=self.attached, hold_duration_s=self.hold_duration,
            vibration_hz=self.estimator.frequency, vibration_amplitude_mm=(self.estimator.amplitude*1000).tolist(),
            seal_progress=min(1.,self.sealing/self.c.seal_time), capture_time=self.capture_time,
            camera_visibility=self.camera.visibility_reason)

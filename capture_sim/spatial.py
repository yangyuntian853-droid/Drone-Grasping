"""XYZ visual tracking and contact-gated vacuum on an AUBO i16 research model."""
from collections import deque
import cv2
import mujoco
import numpy as np
from .vision import DepthCamera, PAYLOAD_HALF_EXTENTS, TagCamera
from .world import World
from .aubo import JOINTS, KP, KV, SPEED_LIMITS, robot_xml, actuators_xml, inverse_kinematics
from .reacquisition import WristViewpointSearch

CONTROL_PERIOD = .02
CONTROL_LEAD = .025
STANDOFF_GAP = .08
SEAL_GAP = .0015
FINAL_CLOSING_SPEED = .035
RETREAT_SPEED = .14
PAD_OFFSET = PAYLOAD_HALF_EXTENTS[2]
PIVOT = np.array([0., 0., 1.7])
VALVE_GAP_MIN = -.002
VALVE_GAP_MAX = .008
LOCK_OBSERVATIONS = 6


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
        self.harmonic = None
        self.locked_frequency = 0.
        self.proposed_frequency = 0.
        self.proposed_updates = 0
        self.clean_filter = None
        self.coefficients = None
        self.filter_state = None
        self.filter_cov = None

    def update(self, timestamp, position, covariance, rotation, *, source_changed=False):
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
        innovation = self.update_filter(timestamp,p,R)
        if source_changed:
            # The depth fit measures a pad normal; its in-plane axes use a
            # canonical convention and can differ from the tag's body axes.
            self.angular_velocity[:] = 0.
        elif self.t is not None and self.samples:
            delta, _ = cv2.Rodrigues(rotation@self.rotation.T)
            observed = delta[:,0]/(timestamp-self.t)
            observed *= min(1., 3./max(np.linalg.norm(observed), 1e-9))
            self.angular_velocity = .7*self.angular_velocity+.3*observed
        self.t = timestamp
        self.rotation = rotation.copy()
        self.samples.append((timestamp, p.copy(), float(np.trace(R)/3), innovation))
        self.accepted += 1
        self.fit()
        return True

    def fit(self):
        times = np.array([s[0]-self.t for s in self.samples])
        values = np.array([s[1] for s in self.samples])
        self.fit_trend(times, values)
        span = -times[0]
        if len(times) < 24 or span < 1.:
            self.frequency = self.locked_frequency = self.proposed_frequency = 0.
            self.proposed_updates = 0
            self.amplitude = np.zeros(3)
            self.harmonic = self.clean_filter = None
            return

        # Remove smooth swing and trend from position and raw EKF innovations.
        # A repeatable sub-noise displacement accumulates evidence across frames.
        trend = np.polynomial.legendre.legvander(2*times/span+1, 9)
        orthogonal_trend, _ = np.linalg.qr(trend)
        residual = values-orthogonal_trend@(orthogonal_trend.T@values)
        innovations = np.array([s[3] for s in self.samples])
        model_residual = innovations-orthogonal_trend@(orthogonal_trend.T@innovations)
        use_model_evidence = self.on_swing_shell(self.filter_state)
        max_freq = min(8., .4*min(self.c.fps, (len(times)-1)/span))
        fits = {}
        low_frequency_score = 0.
        for frequency in np.arange(1.5, max_freq+1e-9, .25):
            if frequency >= 2. and frequency*span < 2.5:
                continue
            phase = 2*np.pi*frequency*times
            harmonic_basis = np.column_stack((np.sin(phase), np.cos(phase)))
            basis = harmonic_basis-orthogonal_trend@(orthogonal_trend.T@harmonic_basis)
            score, harmonic = self.harmonic_evidence(residual, basis)
            if frequency < 2.:
                # Test slow forcing as a competing explanation without using it
                # for compensation. Otherwise leakage can pin the fit to 2 Hz.
                low_frequency_score = max(low_frequency_score, score)
                continue
            if score < 1.3*low_frequency_score+3:
                continue
            amplitude = np.max(np.linalg.norm(harmonic, axis=0))
            if not .00035 <= amplitude < .008:
                continue
            if use_model_evidence:
                # Smooth large-angle swing can have higher harmonics in XYZ.
                # Those harmonics should not appear in the physical predictions' errors.
                innovation_score, _ = self.harmonic_evidence(model_residual, basis)
                if innovation_score < 18.:
                    continue
            fits[float(frequency)] = (score, harmonic)

        previous_frequency = self.locked_frequency
        self.update_vibration_lock(fits)
        if self.locked_frequency not in fits:
            self.frequency = 0.
            self.amplitude = np.zeros(3)
            self.harmonic = self.clean_filter = None
            return
        self.frequency = self.locked_frequency
        _, self.harmonic = fits[self.frequency]
        self.amplitude = np.linalg.norm(self.harmonic, axis=0)
        phase = 2*np.pi*self.frequency*times
        clean = values-np.column_stack((np.sin(phase), np.cos(phase)))@self.harmonic
        self.fit_trend(times, clean)
        self.update_clean_filter(times, clean, self.frequency != previous_frequency)

    @staticmethod
    def harmonic_evidence(residual, basis):
        harmonic = np.linalg.lstsq(basis, residual, rcond=None)[0]
        remaining = residual-basis@harmonic
        noise_floor = residual.size*.00025**2
        score = residual.size*np.log(max(np.sum(residual**2), 1e-12)
                                     / max(np.sum(remaining**2), noise_floor))
        return score, harmonic

    def update_vibration_lock(self, fits):
        best = max(fits, key=lambda frequency: fits[frequency][0], default=0.)
        best_score = fits.get(best, (0., None))[0]
        locked_score = fits.get(self.locked_frequency, (0., None))[0]
        if self.locked_frequency and locked_score >= 22 and locked_score >= .8*best_score:
            best = self.locked_frequency
        elif best_score < 29:
            best = 0.
        if best == self.locked_frequency:
            self.proposed_frequency = best
            self.proposed_updates = 0
            return
        if best == self.proposed_frequency:
            self.proposed_updates += 1
        else:
            self.proposed_frequency = best
            self.proposed_updates = 1
        if self.proposed_updates >= (3 if best else 5):
            self.locked_frequency = best
            self.proposed_updates = 0

    def update_clean_filter(self, times, values, frequency_changed):
        # Use a second physical filter on the de-vibrated measurements. The raw
        # filter remains independent so it can test and take over after a lost fit.
        if self.clean_filter is None or frequency_changed:
            start = len(times)-10
            state = np.r_[values[start], np.zeros(3)]
            variance = self.samples[-1][2]
            covariance = np.diag([variance, variance, variance, 1., 1., 1.])
        else:
            start = len(times)-2
            state, covariance = self.clean_filter
        for i in range(start+1, len(times)):
            measurement_cov = np.eye(3)*self.samples[i][2]
            state, covariance, _ = self.correct_filter(
                state, covariance, times[i]-times[i-1], values[i], measurement_cov)
        self.clean_filter = state, covariance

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
        def dynamics(x):
            r=x[:3]-PIVOT; v=x[3:]; radius2=max(r@r,.01)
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
            return np.zeros(3)
        self.filter_state, self.filter_cov, innovation = self.correct_filter(
            self.filter_state, self.filter_cov, t-self.t, p, R)
        return innovation

    def correct_filter(self, state, covariance, dt, p, R):
        x,P=self.propagate_filter(state,covariance,dt)
        S=P[:3,:3]+R
        K=np.linalg.solve(S,P[:3,:]).T
        H=np.eye(3,6); A=np.eye(6)-K@H
        innovation = p-x[:3]
        return x+K@innovation, A@P@A.T+K@R@K.T, innovation

    def on_swing_shell(self, state):
        return abs(np.linalg.norm(state[:3]-PIVOT)-self.c.length) < .025

    def predict_harmonic(self, dt):
        if self.harmonic is None:
            return np.zeros(3), np.zeros(3)
        w = 2*np.pi*self.frequency
        s, c = np.sin(w*dt), np.cos(w*dt)
        return np.array([s, c])@self.harmonic, w*np.array([c, -s])@self.harmonic

    def predict(self, timestamp):
        if self.t is None:
            return None
        dt = max(0., timestamp-self.t)
        swing_state, swing_cov = self.clean_filter or (self.filter_state, self.filter_cov)
        vibration_position, vibration_velocity = self.predict_harmonic(dt)
        if self.on_swing_shell(swing_state):
            x,P=self.propagate_filter(swing_state,swing_cov,dt)
            # Propagate the measured orientation by the swing's predicted change.
            # Snapping to the model's absolute normal makes the cup jump when
            # switching between the swing fit and the local trend.
            normal=PIVOT-swing_state[:3]; normal/=np.linalg.norm(normal)
            next_normal=PIVOT-x[:3]; next_normal/=np.linalg.norm(next_normal)
            axis=np.cross(normal,next_normal)
            angle=np.arctan2(np.linalg.norm(axis),normal@next_normal)
            turn=cv2.Rodrigues(axis/max(np.linalg.norm(axis),1e-9)*angle)[0]
            return dict(p=x[:3]+vibration_position,v=x[3:]+vibration_velocity,rotation=turn@self.rotation,
                        sigma=float(np.sqrt(np.linalg.eigvalsh(P[:3,:3]).max())),cov=P[:3,:3])
        basis = [dt**i for i in range(self.degree+1)]
        derivative = [0.] + [i*dt**(i-1) for i in range(1, self.degree+1)]
        p = np.array(basis)@self.coefficients+vibration_position
        v = np.array(derivative)@self.coefficients+vibration_velocity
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
            <geom name="payload" type="box" size="{' '.join(map(str, PAYLOAD_HALF_EXTENTS))}" mass=".3" rgba=".95 .65 .2 1"/>
            <site name="target"/><site name="pad" pos="0 0 {-PAD_OFFSET}"/>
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
        self.payload_geom = self.model.geom('payload').id
        self.cup_geom = self.model.geom('cup').id
        self.robot_geoms = {self.model.geom(name).id for name in (
            'robot_base_geom', 'stem', 'cup', 'wrist_camera',
            *(f'arm_link_{i}' for i in range(6)))}
        self.preseal_contact_impulse = 0.
        self.peak_preseal_contact_speed = 0.
        self.preseal_non_cup_contact = False
        self.touching_payload = set()
        mujoco.mj_forward(self.model, self.data)
        self.home_position = self.site('wrist_origin')[0]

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

    def step(self, desired, velocity, contact_guard=None):
        if desired is None:
            desired = self.command.copy(); velocity = np.zeros(6)
        speed_limit = np.minimum(self.c.joint_speed, SPEED_LIMITS)
        dv = np.clip(10*(desired-self.command)+velocity, -speed_limit, speed_limit)
        if contact_guard is not None:
            normal, normal_speed_limit, target_velocity = contact_guard
            jacobian = np.zeros((3, self.model.nv))
            mujoco.mj_jacSite(self.model, self.data, jacobian, None, self.model.site('tool').id)
            tool_jacobian = jacobian[:, self.arm_v]
            if target_velocity is not None:
                relative_velocity = tool_jacobian@dv-target_velocity
                tangent = relative_velocity-normal*(relative_velocity@normal)
                tangent_speed = np.linalg.norm(tangent)
                if tangent_speed > .16:
                    correction = tangent*(1-.16/tangent_speed)
                    dv -= tool_jacobian.T@np.linalg.solve(
                        tool_jacobian@tool_jacobian.T+np.eye(3)*.001, correction)
            normal_jacobian = normal@tool_jacobian
            norm_squared = normal_jacobian@normal_jacobian
            if norm_squared > 1e-6:
                excess = max(0., float(normal_jacobian@dv)-normal_speed_limit)
                dv -= excess/norm_squared*normal_jacobian
                dv *= min(1., 1/max(np.max(np.abs(dv)/speed_limit), 1e-9))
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
            if not self.data.eq_active[0]:
                self.measure_preseal_contact()
            mujoco.mj_step(self.model, self.data)
            mujoco.mj_forward(self.model, self.data)
            self.peak_joint_speed = np.maximum(self.peak_joint_speed, np.abs(self.data.qvel[self.arm_v]))
            self.peak_actuator_torque = np.maximum(self.peak_actuator_torque, np.abs(self.data.actuator_force))
            self.step_max_penetration = max(self.step_max_penetration, max([0.] + [-float(c.dist) for c in self.data.contact]))

    def measure_preseal_contact(self):
        """Measure actual robot-to-payload contacts before vacuum attachment."""
        touching = set()
        for i, contact in enumerate(self.data.contact):
            if contact.dist > 0 or self.payload_geom not in contact.geom:
                continue
            robot_geom = int(contact.geom[1] if contact.geom[0] == self.payload_geom else contact.geom[0])
            if robot_geom not in self.robot_geoms:
                continue
            touching.add(robot_geom)
            self.preseal_non_cup_contact |= robot_geom != self.cup_geom
            force = np.zeros(6)
            mujoco.mj_contactForce(self.model, self.data, i, force)
            self.preseal_contact_impulse += max(0., force[0])*self.model.opt.timestep
            if robot_geom not in self.touching_payload:
                jacobian = np.zeros((3, self.model.nv))
                mujoco.mj_jac(self.model, self.data, jacobian, None, contact.pos,
                              self.model.geom_bodyid[robot_geom])
                robot_velocity = jacobian@self.data.qvel
                mujoco.mj_jac(self.model, self.data, jacobian, None, contact.pos,
                              self.model.geom_bodyid[self.payload_geom])
                payload_velocity = jacobian@self.data.qvel
                closing = float((robot_velocity-payload_velocity)@contact.frame[:3])
                if contact.geom[0] == self.payload_geom:
                    closing = -closing
                self.peak_preseal_contact_speed = max(self.peak_preseal_contact_speed, closing)
        self.touching_payload = touching


def pose_command(state, gap):
    normal = state['rotation'][:, 2]
    # A circular cup needs normal alignment. Keep its twist stable for the wrist camera.
    x_axis = np.array([1.,0.,0.])-normal*normal[0]
    x_axis /= np.linalg.norm(x_axis)
    R = np.column_stack([x_axis,np.cross(normal,x_axis),normal])
    wrist = state['p']-R[:, 2]*(PAD_OFFSET+.06+gap)
    return flange_command(wrist, R)


def flange_command(position, R):
    pitch = np.arcsin(np.clip(-R[2, 0], -1, 1))
    roll = np.arctan2(R[2, 1], R[2, 2])
    yaw = np.arctan2(R[1, 0], R[0, 0])
    return np.r_[position, yaw, pitch, roll]


class SpatialSimulation:
    def __init__(self, config):
        self.c = config
        self.world = SpatialWorld(config)
        self.tag_camera = (None if config.spatial_vision == 'depth' else
                           TagCamera(config.camera_profile, spatial=True, pixel_noise_px=config.pixel_noise_px))
        self.depth_camera = (DepthCamera(pivot=PIVOT)
                             if config.camera_profile == 'd405_wrist' and config.spatial_vision != 'tag' else None)
        self.camera = self.tag_camera or self.depth_camera
        self.estimator = SpatialEstimator(config)
        self.rng = np.random.default_rng(config.seed)
        self.depth_rng = np.random.default_rng(np.random.SeedSequence([config.seed, 1]))
        self.pending = deque()
        self.trace = deque(maxlen=180)
        self.records = []; self.observations = []; self.prediction_records = []
        self.next_frame = self.next_control = 0.
        self.desired = None; self.velocity = np.zeros(6)
        self.frames = self.detected = 0
        self.phase = 'WAITING'; self.reason = '等待 XYZ 视觉观测'
        self.plan = None; self.measurement = None
        self.vision_source = None
        self.observations_by_source = {'tag': 0, 'depth': 0}
        self.depth_frame_valid = False
        self.depth_gap_m = None
        self.viewpoint_search = (WristViewpointSearch(self.world, PIVOT)
                                 if config.camera_profile == 'd405_wrist' else None)
        self.target_locked = False
        self.lock_frames = 0
        self.lock_after = 0.
        self.lock_count = 0
        self.first_lock_time = None
        self.search_used = False
        self.aligning_from_search = False
        self.vacuum_on = False; self.pressure_kpa = 0.
        self.ready_time = self.sealing = 0.
        self.ready_capture_time = None
        self.first_vacuum_source = None
        self.first_vacuum_gap_mm = None
        self.capture_time = None
        self.max_penetration = 0.
        self.approach_gap = STANDOFF_GAP
        self.synchronized_time = 0.
        self.contact_guard = None
        self.last_contact_normal = None
        self.retreat_position = None
        self.returning_to_observe = False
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

    @property
    def observation_fresh(self):
        return self.estimator.t is not None and self.time-self.estimator.t <= self.c.max_age

    def observe(self):
        t = self.time
        p = self.world.site('target')[0]
        R = self.world.target_rotation()
        wrist_pose = self.world.camera_pose() if self.c.camera_profile == 'd405_wrist' else None
        hidden = self.rng.random() < self.c.dropout or self.c.occlusion_start <= t < self.c.occlusion_start+self.c.occlusion_duration
        noise_m = self.c.noise_mm/1000
        result = None
        source = 'tag'
        if self.tag_camera is not None:
            camera = self.tag_camera
            if wrist_pose is not None:
                camera.set_pose(wrist_pose)
            corners = camera.project(p, R)[0]
            tag_hidden = hidden or self.world.camera_occluded(camera.C, corners)
            frame = camera.render(p, R, self.rng, noise_m, tag_hidden)
            result = camera.detect(frame, noise_m)
            self.camera = camera
        if result is None and self.depth_camera is not None:
            source = 'depth'
            camera = self.depth_camera
            if wrist_pose is not None:
                camera.set_pose(wrist_pose)
            depth_hidden = hidden or self.world.camera_occluded(camera.C, camera.visibility_points(p, R))
            depth = camera.render(p, R, self.depth_rng, noise_m, depth_hidden)
            result = camera.detect(depth, noise_m)
            self.camera = camera
        self.frames += 1
        if result is not None:
            self.detected += 1
        # Deliver invalid depth samples too, so the valve gate can distinguish a
        # missed detection from a new measurement that has yet to arrive.
        if result is not None or source == 'depth':
            self.pending.append((t+self.c.latency_ms/1000, t, source, result))

    def deliver_observations(self):
        while self.pending and self.pending[0][0] <= self.time+1e-9:
            _, capture_time, source, result = self.pending.popleft()
            if result is None:
                self.depth_frame_valid = False
                continue
            position, covariance, rotation, _ = result
            changed = self.vision_source is not None and source != self.vision_source
            # The expected swing shell helps reject a similar-looking object
            # outside the calibrated working region.
            in_workspace = source != 'depth' or abs(np.linalg.norm(position-PIVOT)-self.c.length) <= .06
            accepted = bool(in_workspace and self.estimator.update(
                capture_time, position, covariance, rotation, source_changed=changed))
            if source == 'depth':
                self.depth_frame_valid = accepted
            self.observations.append(dict(t_capture=capture_time, t_delivery=self.time,
                x=position[0], y=position[1], z=position[2], source=source, accepted=accepted))
            if accepted:
                self.measurement = position.tolist()
                self.vision_source = source
                self.observations_by_source[source] += 1
                if not self.target_locked and capture_time >= self.lock_after:
                    self.lock_frames = min(LOCK_OBSERVATIONS, len(self.estimator.samples),
                                           self.lock_frames+1)
                    if self.lock_frames >= 2 and self.viewpoint_search is not None:
                        self.viewpoint_search.defer_if_waiting(self.time)
                if changed:
                    self.ready_time = self.synchronized_time = 0.
                    self.depth_gap_m = None
                    if not self.attached:
                        self.vacuum_on = False

    def depth_gap(self, current, tool):
        """Measure the signed pad-to-cup gap after advancing the captured depth fit."""
        if (self.vision_source != 'depth' or not self.depth_frame_valid
                or self.time-self.estimator.t > self.c.max_age):
            return None
        at_capture = self.estimator.predict(self.estimator.t)
        correction = np.asarray(self.measurement)-at_capture['p']
        if np.linalg.norm(correction) > .012:
            return None
        normal = current['rotation'][:, 2]
        # Retain the measured centre and use the estimator only for its motion
        # from acquisition time to control time. Never compare at mixed times.
        pad = current['p']+correction-PAD_OFFSET*normal
        return float((pad-tool)@normal)

    def control(self):
        self.plan = None; self.velocity = np.zeros(6); self.desired = None
        self.contact_guard = None
        self.depth_gap_m = None
        if self.done:
            self.vacuum_on = False
            return
        if self.attached:
            self.desired = self.hold_command.copy()
            self.vacuum_on = True
            self.phase = 'HOLD'
            self.reason = '负压已确认，六轴减速保持吸附姿态'
            return
        if not self.observation_fresh:
            if self.target_locked:
                self.release_lock()
            self.lock_frames = 0
            self.retreat('目标丢失，先沿最后可信法向退离', search=True)
            return
        if self.target_locked and len(self.estimator.samples) < LOCK_OBSERVATIONS:
            # A new frame can arrive after a gap before the next control tick
            # notices that the prior lock expired.
            self.release_lock()
            self.lock_after = self.estimator.samples[0][0]
            self.lock_frames = len(self.estimator.samples)
        command_time = self.time+CONTROL_LEAD
        state = self.estimator.predict(command_time)
        if not self.target_locked and not self.confirm_lock(state):
            return
        if 2*state['sigma'] > self.c.position_tolerance:
            self.retreat('空间预测误差超限，退离并等待稳定观测')
            return
        forecast = self.estimator.predict(self.time+self.c.horizon)
        self.forecasts.append((self.time, self.time+self.c.horizon, forecast['p'].copy()))
        tool, tool_velocity = self.world.site('tool')
        tool_R = self.world.data.xmat[self.world.model.body('wrist').id].reshape(3, 3)
        normal = state['rotation'][:, 2]
        contact = state['p']-PAD_OFFSET*normal
        current = self.estimator.predict(self.time)
        current_normal = current['rotation'][:, 2]
        current_contact = current['p']-PAD_OFFSET*current_normal
        displacement = current_contact-tool
        gap = float(displacement@current_normal)
        self.depth_gap_m = self.depth_gap(current, tool)
        tangent_error = np.linalg.norm(displacement-gap*current_normal)
        later = self.estimator.predict(command_time+.01)
        contact_velocity = (later['p']-PAD_OFFSET*later['rotation'][:,2]-contact)/.01
        if self.estimator.frequency:
            # Compare the present cup speed to the present phase of the
            # vibration. The lead remains useful for the future IK reference.
            normal_rate = (normal-current_normal)/CONTROL_LEAD
            contact_velocity = current['v']-PAD_OFFSET*normal_rate
        speed_error = np.linalg.norm(tool_velocity-contact_velocity)
        normal_speed = float(contact_velocity@current_normal)
        closing = float(tool_velocity@current_normal)-normal_speed
        alignment = float(tool_R[:, 2]@current_normal)
        synchronized = (tangent_error < .018 and speed_error < .18
                        and alignment > np.cos(np.deg2rad(8)) and 2*state['sigma'] < .015)
        self.synchronized_time = self.synchronized_time+CONTROL_PERIOD if synchronized else 0.
        approach_allowed = self.synchronized_time >= .06
        if approach_allowed:
            rate = .08 if gap > .02 else FINAL_CLOSING_SPEED
            self.approach_gap = max(SEAL_GAP, self.approach_gap-rate*CONTROL_PERIOD)
        elif not synchronized:
            if tangent_error > .028 or speed_error > .24 or alignment < np.cos(np.deg2rad(10)):
                self.approach_gap = min(STANDOFF_GAP, max(.028, self.approach_gap+RETREAT_SPEED*CONTROL_PERIOD))
        # Near the surface, cap relative normal speed independently of joint limits.
        # Subtract position uncertainty and cup-edge displacement when computing
        # the available braking distance.
        edge_clearance = .03*np.sqrt(max(0., 1-alignment**2))
        clearance = gap-edge_clearance-2*current['sigma']
        braking_clearance = clearance-.04*max(0., closing-FINAL_CLOSING_SPEED)
        closing_limit = min(.16, np.sqrt(FINAL_CLOSING_SPEED**2+.8*max(0., braking_clearance-.005)))
        if not synchronized and braking_clearance < .035:
            closing_limit = -min(.06, max(0., .035-braking_clearance)*3)
        if braking_clearance < .065:
            if not synchronized:
                closing_limit -= min(.14, .6*max(0., closing-closing_limit))
            tangent_target = contact_velocity if braking_clearance < .035 and tangent_error < .08 else None
            self.contact_guard = (current_normal, normal_speed+closing_limit, tangent_target)
        command = pose_command(state, self.approach_gap)
        if (np.any(command[:3] < [-1, -1, .2]) or np.any(command[:3] > [1, 1, 1.5])
                or abs(command[4]) > 1.3):
            self.retreat('目标超出安装工作空间，退离并等待')
            return
        q = inverse_kinematics(self.world,command,self.world.command)
        q_next = None if q is None else inverse_kinematics(self.world,pose_command(later,self.approach_gap),q)
        if q is None or q_next is None:
            self.retreat('六轴 IK 未收敛，退离并等待')
            return
        velocity = (q_next-q)/.01
        if self.aligning_from_search:
            actual_q = self.world.data.qpos[self.world.arm_q]
            speed_limit = np.minimum(self.c.joint_speed, SPEED_LIMITS)
            requested_speed = np.clip(10*(q-self.world.command)+velocity, -speed_limit, speed_limit)
            next_reference = self.world.command+requested_speed*(2*CONTROL_PERIOD)
            if not self.viewpoint_search.clear_path(actual_q, next_reference, check_sweep=False):
                self.release_lock()
                self.retreat('当前视角到接近姿态受阻，退回重新观察')
                return
            self.aligning_from_search = np.max(np.abs(q-actual_q)) > .10 or not synchronized
        self.velocity = velocity
        self.desired = q
        self.last_contact_normal = current_normal
        self.retreat_position = None
        self.returning_to_observe = False
        self.plan = dict(time=command_time, p=contact.tolist(), sigma=state['sigma'])
        self.phase = 'SOFT_APPROACH' if approach_allowed else 'MATCH_SPEED'
        self.reason = '限制相对闭合速度，沿法向接近' if approach_allowed else '保留间距，匹配目标速度与法向'
        # Valve command uses vision plus robot proprioception, not target truth.
        depth_ready = self.vision_source != 'depth' or (
            self.depth_gap_m is not None and VALVE_GAP_MIN <= self.depth_gap_m <= VALVE_GAP_MAX)
        ready = (not self.aligning_from_search and self.synchronized_time >= .06
                 and VALVE_GAP_MIN <= gap <= VALVE_GAP_MAX
                 and depth_ready
                 and tangent_error < .014 and speed_error < .13
                 and abs(closing) < .065
                 and alignment > np.cos(np.deg2rad(8))
                 and 2*state['sigma'] < .015
                 and np.max(self.estimator.amplitude) < .008)
        if not ready:
            self.ready_time = 0.
            self.vacuum_on = False
            if self.vision_source == 'depth' and self.synchronized_time >= .06 and gap <= VALVE_GAP_MAX:
                if self.depth_gap_m is None:
                    self.reason = '等待新的有效深度观测'
                elif not depth_ready:
                    self.reason = '深度估计法向间隙超出吸盘启动范围'
            return
        if self.ready_time == 0.:
            self.ready_capture_time = self.estimator.t
        self.ready_time += CONTROL_PERIOD
        # A single depth observation cannot authorize the entire trigger dwell.
        updated_during_dwell = self.vision_source != 'depth' or self.estimator.t > self.ready_capture_time
        if self.ready_time >= .06 and updated_during_dwell:
            self.vacuum_on = True
            if self.first_vacuum_source is None:
                self.first_vacuum_source = self.vision_source
                self.first_vacuum_gap_mm = 1000*(self.depth_gap_m if self.vision_source == 'depth' else gap)
            self.phase = 'VACUUM_ON'; self.reason = '抓取门限持续满足，已启动模拟吸盘'

    def confirm_lock(self, state):
        if self.lock_frames >= LOCK_OBSERVATIONS and 2*state['sigma'] <= self.c.position_tolerance:
            self.target_locked = True
            self.lock_count += 1
            if self.first_lock_time is None:
                self.first_lock_time = self.time
            if self.viewpoint_search is not None:
                self.aligning_from_search = self.viewpoint_search.view_index is not None
                self.viewpoint_search.reset()
            return True
        if self.retreat_position is not None and not self.returning_to_observe:
            self.retreat('退离期间继续确认目标', search=True)
            return False
        if self.lock_frames >= 2:
            if (self.retreat_position is not None and self.viewpoint_search is not None
                    and self.viewpoint_search.phase == 'WAIT'):
                # Keep returning to the observation pose while fresh evidence
                # is accumulating. Do not start a new scan over that evidence.
                self.retreat('退回观察位，同时确认目标')
                return False
            self.phase = 'CONFIRM_TARGET'
            self.reason = f'确认目标，已收到 {self.lock_frames}/{LOCK_OBSERVATIONS} 帧有效观测'
            return False
        self.retreat('等待可靠目标观测', search=True)
        return False

    def release_lock(self):
        self.target_locked = self.aligning_from_search = False
        self.lock_frames = 0
        self.lock_after = self.time

    def scan_for_target(self):
        self.desired = self.viewpoint_search.command(self.time)
        search_phase = self.viewpoint_search.phase
        if search_phase == 'SWEEP':
            self.search_used = True
            self.phase = 'SEARCH_TARGET'
            self.reason = '调整腕部相机视角，搜索配重'
        elif search_phase == 'LOWER':
            self.phase = 'RETRACT'
            self.reason = '收回至低位，准备搜索配重'
        elif search_phase == 'EXHAUSTED':
            self.phase = 'SEARCH_WAIT'
            self.reason = '已检查搜索视角，等待目标进入视野'

    def retreat(self, reason, *, search=False):
        self.vacuum_on = False
        self.ready_time = self.synchronized_time = 0.
        self.approach_gap = STANDOFF_GAP
        self.phase = 'WAITING'
        self.reason = reason if self.last_contact_normal is not None else '等待 XYZ 视觉观测'
        if self.last_contact_normal is None:
            if search and self.viewpoint_search is not None:
                self.scan_for_target()
            return
        normal = self.last_contact_normal
        position, _ = self.world.site('wrist_origin')
        if self.retreat_position is None and not self.returning_to_observe:
            self.retreat_position = position-.045*normal
        if not self.returning_to_observe and (position-self.retreat_position)@normal <= .006:
            self.returning_to_observe = True
        if not self.returning_to_observe:
            self.phase = 'RETRACT'
            rotation = self.world.data.xmat[self.world.model.body('wrist').id].reshape(3, 3)
            goal = flange_command(self.retreat_position, rotation)
            self.contact_guard = (normal, 0., None)
        else:
            home = self.world.home_position
            if (search and self.viewpoint_search is not None
                    and (self.viewpoint_search.started_at is not None
                         or np.linalg.norm(position-home) < .025)):
                self.scan_for_target()
                if self.viewpoint_search.phase != 'WAIT':
                    return
            self.reason = '已退离，沿低位路径返回观察位置'
            # Leave room for the camera above the flange during the lateral return.
            travel_height = home[2]-.075
            goal = np.r_[home, np.zeros(3)]
            if np.linalg.norm(position[:2]-home[:2]) > .015:
                goal[2] = travel_height
                if position[2] > travel_height+.008:
                    goal[:2] = position[:2]
        offset = goal[:3]-position
        max_offset = .055 if self.returning_to_observe else .025
        goal[:3] = position+offset*min(1., max_offset/max(np.linalg.norm(offset), 1e-9))
        self.desired = inverse_kinematics(self.world, goal, self.world.command)

    def step(self):
        if self.done: return
        if self.time+1e-9 >= self.next_frame:
            self.observe(); self.next_frame += 1/self.c.fps
        self.deliver_observations()
        if self.time+1e-9 >= self.next_control:
            self.control(); self.next_control = self.time+CONTROL_PERIOD
        self.world.step(self.desired, self.velocity, self.contact_guard)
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
            vision_source=self.vision_source, depth_gap_mm=self.reported_depth_gap_mm,
            target_locked=self.target_locked and self.observation_fresh,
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

    @property
    def reported_depth_gap_mm(self):
        if self.depth_gap_m is not None and self.depth_frame_valid and self.observation_fresh:
            return 1000*self.depth_gap_m
        return None

    def summary(self):
        return dict(config=self.c.dict(), robot_model='AUBO_i16_source_kinematics_primitive_collision',
            frames=self.frames, detections=self.detected, detection_rate=self.detected/max(1,self.frames),
            accepted=self.estimator.accepted, rejected=self.estimator.rejected,
            observations_by_source=dict(self.observations_by_source),
            lock_count=self.lock_count, first_lock_time_s=self.first_lock_time,
            viewpoint_search_used=self.search_used,
            first_vacuum_source=self.first_vacuum_source, first_vacuum_gap_mm=self.first_vacuum_gap_mm,
            forecast_rmse_mm=(1000*float(np.sqrt(np.mean([r['error_m']**2 for r in self.prediction_records])))
                              if self.prediction_records else None),
            forecast_samples=len(self.prediction_records), capture_condition_met=self.capture_time is not None,
            first_capture_time_s=self.capture_time, max_penetration_mm=1000*self.max_penetration,
            hold_success=self.completed_hold_success or (self.attached and self.hold_duration >= 1.), hold_duration_s=self.hold_duration,
            max_hold_duration_s=self.max_hold_duration, seal_losses=self.seal_losses, max_suction_force_n=self.max_suction_force,
            peak_joint_speed_rad_s=self.world.peak_joint_speed.tolist(),
            peak_actuator_torque_nm=self.world.peak_actuator_torque.tolist(),
            preseal_contact_impulse_ns=self.world.preseal_contact_impulse,
            peak_preseal_contact_speed_mps=self.world.peak_preseal_contact_speed,
            preseal_non_cup_contact=bool(self.world.preseal_non_cup_contact),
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
            vision_source=self.vision_source, depth_gap_mm=self.reported_depth_gap_mm,
            target_locked=self.target_locked and self.observation_fresh, lock_frames=self.lock_frames,
            search_view=None if self.viewpoint_search is None else self.viewpoint_search.view_index,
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
            camera_visibility=self.camera.visibility_reason,
            camera_image_source='depth' if self.camera is self.depth_camera else 'tag',
            depth_detection_reason=None if self.depth_camera is None else self.depth_camera.detection_reason)

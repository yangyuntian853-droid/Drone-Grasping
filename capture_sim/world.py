import mujoco
import numpy as np
from .geometry import BASE, LINKS, PAYLOAD_HALF, TOOL_LENGTH, ik


def model_xml(c):
    a, b = LINKS
    camera_geom = '' if c.camera_profile == 'fixed' else f'''
            <geom name="wrist_camera" type="box" pos="0 {c.camera_lateral_offset} {c.camera_up_offset}" size=".021 .012 .021" mass=".06" rgba=".2 .3 .8 1"/>
            <geom name="camera_mount" type="capsule" fromto="0 0 0 0 {c.camera_lateral_offset} {c.camera_up_offset}" size=".008" mass=".02"/>'''
    # Rigid-body contact is enabled. Vacuum sealing/load transfer is not modeled.
    return f'''<mujoco model="Swinging payload bench">
    <compiler angle="radian"/>
    <option timestep="{c.dt/10}" integrator="implicitfast" gravity="0 0 -9.81" iterations="100"/>
    <visual><global offwidth="960" offheight="720"/><headlight ambient=".4 .4 .4" diffuse=".7 .7 .7"/></visual>
    <default><joint limited="true" range="-2.95 2.95" damping="0.2"/>
    <geom contype="1" conaffinity="1" margin=".001" solref=".001 1" solimp=".99 .999 .001" friction=".5 .01 .001" rgba="0.22 0.5 0.65 1"/></default>
    <worldbody>
      <light pos="0 -2 3" dir="0 1 -1" diffuse=".8 .8 .8"/>
      <camera name="overview" pos="1.6 -3 1.9" xyaxes=".882 .471 0 -.134 .25 .959"/>
      <geom type="plane" size="3 3 .1" rgba=".12 .16 .2 1"/>
      <geom name="support" type="capsule" fromto="0 .3 .025 0 .3 1.7" size=".025" rgba=".35 .4 .45 1"/>
      <geom name="crossbar" type="capsule" fromto="0 .3 1.73 0 0 1.73" size=".02" rgba=".35 .4 .45 1"/>
      <geom name="base" type="cylinder" pos="{BASE[0]} -.15 .1" size=".1 .1" rgba=".25 .3 .35 1"/>
      <body name="pendulum" pos="0 0 1.7">
        <joint name="swing" axis="0 -1 0" limited="false" damping="{.3*c.length**2*c.damping}"/>
        <geom name="rod" type="capsule" fromto="0 0 0 0 0 {-c.length+PAYLOAD_HALF}" size=".004" mass=".001" rgba=".6 .7 .75 1"/>
        <geom name="payload" type="box" pos="0 0 {-c.length}" size=".065 .025 .065" mass=".3" rgba=".95 .65 .2 1"/>
        <site name="target" pos="0 0 {-c.length}" size=".015" rgba="1 .8 .2 0"/>
        <site name="contact_target" pos="0 0 {-c.length-PAYLOAD_HALF}" size=".007" rgba="1 1 .5 0"/>
      </body>
      <body name="shoulder" pos="{BASE[0]} -.15 {BASE[1]}" gravcomp="1">
        <joint name="q1" axis="0 -1 0"/>
        <geom name="upper_arm" type="capsule" fromto="0 0 0 {a} 0 0" size=".035" mass=".7"/>
        <body name="elbow" pos="{a} 0 0" gravcomp="1">
          <joint name="q2" axis="0 -1 0"/>
          <geom name="forearm" type="capsule" fromto="0 0 0 {b} 0 0" size=".028" mass=".5"/>
          <body name="wrist" pos="{b} 0 0" gravcomp="1">
            <joint name="q3" axis="0 -1 0"/>
            {camera_geom}
            <geom name="tool_bracket" type="capsule" fromto="0 0 0 0 .15 0" size=".012" mass=".04" rgba=".4 .6 .65 1"/>
            <geom name="cup_stem" type="cylinder" pos="0 .15 .022" size=".012 .022" mass=".04" rgba=".4 .6 .65 1"/>
            <geom name="cup" type="cylinder" pos="0 .15 {TOOL_LENGTH-.008}" size=".03 .008" mass=".04" rgba=".2 .85 .7 1"/>
            <site name="wrist_origin" size=".005" rgba=".2 1 .8 0"/>
            <site name="tool" pos="0 .15 {TOOL_LENGTH}" size=".005" rgba=".2 1 .8 0"/>
          </body>
        </body>
      </body>
    </worldbody>
    <actuator>
      <position joint="q1" kp="350" kv="40" ctrlrange="-2.95 2.95" forcerange="-30 30"/>
      <position joint="q2" kp="300" kv="30" ctrlrange="-2.95 2.95" forcerange="-25 25"/>
      <position joint="q3" kp="80" kv="8" ctrlrange="-2.95 2.95" forcerange="-5 5"/>
    </actuator></mujoco>'''


class World:
    def __init__(self, config):
        self.c = config
        self.model = mujoco.MjModel.from_xml_string(model_xml(config))
        self.data = mujoco.MjData(self.model)
        self.data.qvel[0] = config.initial_speed
        self.data.qpos[0] = np.deg2rad(config.amplitude_deg)
        self.data.qpos[1:] = ik([0., .64] if config.camera_profile == 'd405_wrist' else [-.45, .85], 0.)
        self.command = self.data.qpos[1:].copy()
        self.command_velocity = np.zeros(3)
        self.data.ctrl[:] = self.command
        mujoco.mj_forward(self.model, self.data)
        self.step_max_penetration = 0.

    def step(self, desired, feedforward=None):
        if desired is None:
            desired = self.command.copy()
        velocity = np.zeros(3) if feedforward is None else np.asarray(feedforward)
        dv = np.clip((desired-self.command)*10 + velocity, -self.c.joint_speed, self.c.joint_speed)
        self.command_velocity += np.clip(dv-self.command_velocity, -self.c.joint_accel*self.c.dt, self.c.joint_accel*self.c.dt)
        self.command = np.clip(self.command+self.command_velocity*self.c.dt, -2.94, 2.94)
        self.data.ctrl[:] = self.command
        self.step_max_penetration = 0.
        for _ in range(10):
            t = self.data.time
            torque = 0.
            if self.c.motion_profile == 'driven':
                torque = self.c.disturbance_nm*np.sin(2*np.pi*self.c.disturbance_hz*t)
            elif self.c.motion_profile == 'mixed':
                torque = self.c.disturbance_nm*(np.sin(2*np.pi*self.c.disturbance_hz*t)
                    + .35*np.sin(2*np.pi*2.7*self.c.disturbance_hz*t+.7))
            elif self.c.motion_profile == 'impulse' and 2. <= t < 2.1:
                torque = self.c.disturbance_nm
            self.data.qfrc_applied[0] = torque
            mujoco.mj_step(self.model, self.data)
            # Refresh after integration: both measurements and penetration
            # auditing use the current state, including every physics substep.
            mujoco.mj_forward(self.model, self.data)
            self.step_max_penetration = max(self.step_max_penetration,
                max([0.] + [-float(c.dist) for c in self.data.contact]))

    def site(self, name):
        site = self.model.site(name).id
        jac = np.zeros((3, self.model.nv)); rot = np.zeros_like(jac)
        mujoco.mj_jacSite(self.model, self.data, jac, rot, site)
        return self.data.site_xpos[site, [0, 2]].copy(), (jac@self.data.qvel)[[0, 2]]

    def scene_geometry(self):
        """World-frame MuJoCo geometry for the synchronized browser renderer."""
        return [dict(
            name=self.model.geom(i).name or f'geom_{i}',
            type=mujoco.mjtGeom(int(self.model.geom_type[i])).name.removeprefix('mjGEOM_').lower(),
            size=self.model.geom_size[i].tolist(),
            color=self.model.geom_rgba[i].tolist(),
            position=self.data.geom_xpos[i].tolist(),
            rotation=self.data.geom_xmat[i].tolist(),
        ) for i in range(self.model.ngeom)]

    def contacts(self):
        """All detected geom contacts, excluding intentional connected-body joins."""
        return [{'a': self.model.geom(c.geom1).name, 'b': self.model.geom(c.geom2).name,
                 'distance_m': float(c.dist)} for c in self.data.contact]

    def camera_occluded(self, origin, points):
        """Geometric line-of-sight audit for synthetic tag corners and centre.

        Start outside the camera enclosure; do NOT exclude the entire wrist,
        which would hide cup/bracket occlusions. No target truth goes to control.
        """
        for endpoint in points:
            delta = endpoint-origin
            distance = float(np.linalg.norm(delta))
            if distance <= .035: return True
            direction = delta/distance
            hit_geom = np.array([-1], dtype=np.int32)
            hit = mujoco.mj_ray(self.model, self.data, origin+.035*direction,
                               direction, None, True, -1, hit_geom)
            if 0 <= hit < distance-.035-.002:
                return True
        return False

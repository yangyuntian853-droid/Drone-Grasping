"""AUBO i16 source kinematics/inertia with primitive collision approximations."""
import json
from pathlib import Path

import cv2
import mujoco
import numpy as np

MODEL = json.loads((Path(__file__).parent / 'models/aubo_i16.json').read_text())
JOINTS = [item['name'] for item in MODEL['joints']]
SPEED_LIMITS = np.array([float(item['limit']['velocity']) for item in MODEL['joints']])
KP = np.array([6000., 6000., 4000., 800., 800., 400.])
KV = np.array([250., 250., 160., 40., 40., 20.])


def rotation_rpy(angles):
    roll, pitch, yaw = angles
    rotation_x = cv2.Rodrigues(np.array([roll, 0., 0.]))[0]
    rotation_y = cv2.Rodrigues(np.array([0., pitch, 0.]))[0]
    rotation_z = cv2.Rodrigues(np.array([0., 0., yaw]))[0]
    return rotation_z @ rotation_y @ rotation_x


def robot_xml(tool_xml):
    parts = ['''<body name="robot_base" pos=".36 -.48 .2">
        <geom name="robot_base_geom" type="cylinder" size=".1 .1" rgba=".25 .3 .35 1"/>''']
    for index, joint in enumerate(MODEL['joints']):
        rotation = rotation_rpy(np.fromstring(joint['origin']['rpy'], sep=' '))
        quaternion = np.zeros(4)
        mujoco.mju_mat2Quat(quaternion, rotation.ravel())
        quaternion_text = ' '.join(map(str, quaternion))
        name = 'wrist' if index == 5 else joint['link']
        parts.append(f'<body name="{name}" pos="{joint["origin"]["xyz"]}" quat="{quaternion_text}" gravcomp="1">')
        inertia = ' '.join(map(str, joint['inertia']))
        parts.append(f'<inertial pos="{joint["com"]}" mass="{joint["mass"]}" fullinertia="{inertia}"/>')
        limit = joint['limit']
        parts.append(f'<joint name="{joint["name"]}" axis="{joint["axis"]}" limited="true" range="{limit["lower"]} {limit["upper"]}" damping=".5"/>')
        end = MODEL['joints'][index+1]['origin']['xyz'] if index < 5 else '0 0 .025'
        radius = .045 if index < 3 else .025
        parts.append(f'<geom name="arm_link_{index}" type="capsule" fromto="0 0 0 {end}" size="{radius}" mass="0" rgba=".72 .78 .83 1"/>')
    parts.append(tool_xml)
    parts.append('</body>' * 7)
    return ''.join(parts)


def actuators_xml():
    actuators = []
    for index, name in enumerate(JOINTS):
        effort = MODEL['joints'][index]['limit']['effort']
        actuators.append(f'<position joint="{name}" kp="{KP[index]}" kv="{KV[index]}" forcerange="-{effort} {effort}"/>')
    return ''.join(actuators)


def inverse_kinematics(world, command, seed, iterations=35):
    """Solve a world-frame flange pose using scratch data, preserving physics state."""
    data = world.ik_data
    data.qpos[:] = world.data.qpos
    data.qpos[world.arm_q] = seed
    goal_rotation = rotation_rpy(command[[5, 4, 3]])
    site = world.model.site('wrist_origin').id
    for _ in range(iterations):
        mujoco.mj_forward(world.model, data)
        position_error = command[:3] - data.site_xpos[site]
        current_rotation = data.site_xmat[site].reshape(3, 3)
        rotation_error = cv2.Rodrigues(goal_rotation @ current_rotation.T)[0][:, 0]
        if np.linalg.norm(position_error) < .00005 and np.linalg.norm(rotation_error) < .0005:
            return data.qpos[world.arm_q].copy()
        position_jacobian = np.zeros((3, world.model.nv))
        rotation_jacobian = np.zeros_like(position_jacobian)
        mujoco.mj_jacSite(world.model, data, position_jacobian, rotation_jacobian, site)
        jacobian = np.vstack([position_jacobian[:, world.arm_v], .2*rotation_jacobian[:, world.arm_v]])
        error = np.r_[position_error, .2*rotation_error]
        step = jacobian.T @ np.linalg.solve(jacobian @ jacobian.T + np.eye(6)*.0001, error)
        step *= min(1., .25/max(abs(step).max(), 1e-9))
        data.qpos[world.arm_q] = np.clip(data.qpos[world.arm_q] + step, -6.1, 6.1)
    return None

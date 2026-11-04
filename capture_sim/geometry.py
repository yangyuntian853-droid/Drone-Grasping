import numpy as np

PIVOT = np.array([0., 1.7])  # x,z; y=0 for the planar bench
BASE = np.array([-.65, .25])
LINKS = (.72, .68)
PAYLOAD_HALF = .065
TOOL_LENGTH = .06


def up_axis(theta):
    return np.array([-np.sin(theta), np.cos(theta)])


def contact_point(center, theta):
    """Bottom face of payload, distinct from its observed center."""
    return np.asarray(center)-PAYLOAD_HALF*up_axis(theta)


def wrist_goal(center, theta, gap=.004):
    """Wrist origin which puts cup rim just below the payload surface."""
    return contact_point(center, theta)-(TOOL_LENGTH+gap)*up_axis(theta)


def wrap(x):
    return (x + np.pi) % (2 * np.pi) - np.pi


def point(theta, length):
    return PIVOT + length * np.array([np.sin(theta), -np.cos(theta)])


def tangent(theta, length):
    return length * np.array([np.cos(theta), np.sin(theta)])


def ik(p, theta):
    x, z = np.asarray(p) - BASE
    a, b = LINKS
    c = (x*x + z*z - a*a - b*b)/(2*a*b)
    if not -1 < c < 1:
        return None
    q2 = -np.arccos(c)
    q1 = np.arctan2(z, x) - np.arctan2(b*np.sin(q2), a+b*np.cos(q2))
    q = np.array([wrap(q1), q2, wrap(theta-q1-q2)])
    return q if np.all(np.abs(q) < 2.95) else None


def fk(q):
    elbow = BASE + LINKS[0]*np.array([np.cos(q[0]), np.sin(q[0])])
    tip = elbow + LINKS[1]*np.array([np.cos(q[0]+q[1]), np.sin(q[0]+q[1])])
    return elbow, tip


def wrist_camera_pose(q, lateral=-.27, up=.18):
    """Synthetic mount only: configurable offset relative to planar wrist.

    The planar bench is NOT an AUBO-i16 kinematic model. Real hardware must use
    measured 6-axis flange poses and a calibrated T_flange_camera instead.
    """
    from .handeye import camera_pose
    c, s = np.cos(np.sum(q)), np.sin(np.sum(q))
    T = np.eye(4)
    T[:3, :3] = [[c, 0, -s], [0, 1, 0], [s, 0, c]]
    tip = fk(q)[1]
    T[:3, 3] = [tip[0], -.15, tip[1]]
    mount = np.eye(4)
    mount[:3, :3] = np.array([[1., 0, 0], [0, 0, -1.], [0, 1., 0]]).T
    mount[:3, 3] = [0, lateral, up]
    return camera_pose(T, mount)

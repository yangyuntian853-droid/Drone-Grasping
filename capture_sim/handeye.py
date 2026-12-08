"""Rigid transforms for eye-in-hand observations; metres, camera optical xyz.

T_base_flange must be sampled/interpolated at IMAGE CAPTURE time, never delivery.
This module does not open a robot connection or issue motion commands.
"""
import numpy as np
from collections import deque
import cv2


def rigid_transform(value):
    T = np.asarray(value, dtype=float)
    if T.shape != (4, 4) or not np.isfinite(T).all():
        raise ValueError('Expected finite 4x4 rigid transform')
    R = T[:3, :3]
    if (not np.allclose(T[3], [0, 0, 0, 1], atol=1e-8)
            or not np.allclose(R.T@R, np.eye(3), atol=1e-6)
            or not np.isclose(np.linalg.det(R), 1, atol=1e-6)):
        raise ValueError('Transform must contain a proper rotation and homogeneous last row')
    return T.copy()


def camera_pose(T_base_flange_capture, T_flange_camera):
    return rigid_transform(T_base_flange_capture) @ rigid_transform(T_flange_camera)


def camera_point_to_base(point_camera, covariance_camera, T_base_camera):
    T = rigid_transform(T_base_camera)
    p, cov = np.asarray(point_camera, float), np.asarray(covariance_camera, float)
    if p.shape != (3,) or cov.shape != (3, 3) or not np.isfinite(p).all() or not np.isfinite(cov).all():
        raise ValueError('Expected finite 3D point and 3x3 covariance')
    if not np.allclose(cov, cov.T) or np.linalg.eigvalsh(cov).min() < -1e-12:
        raise ValueError('Covariance must be symmetric positive semidefinite')
    R = T[:3, :3]
    return R@p+T[:3, 3], R@cov@R.T


class FlangePoseBuffer:
    """Interpolate measured flange poses in a shared monotonic time domain.

    Refuse extrapolation and gaps rather than silently using the latest pose.
    The caller converts camera/robot clocks before adding samples or querying.
    """
    def __init__(self, max_gap=.04, capacity=1000):
        if not np.isfinite(max_gap) or max_gap <= 0 or type(capacity) is not int or capacity < 2:
            raise ValueError('Invalid pose buffer limits')
        self.max_gap = max_gap
        self.samples = deque(maxlen=capacity)

    def add(self, timestamp, T_base_flange):
        if not np.isfinite(timestamp) or (self.samples and timestamp <= self.samples[-1][0]):
            raise ValueError('Pose timestamps must be finite and strictly increasing')
        self.samples.append((float(timestamp), rigid_transform(T_base_flange)))

    def at(self, capture_time):
        if not np.isfinite(capture_time): raise ValueError('Invalid capture time')
        for index, (time, T) in enumerate(self.samples):
            if abs(time-capture_time) < 1e-9: return T.copy()
            if time > capture_time:
                if index == 0: break
                before, A = self.samples[index-1]
                if time-before > self.max_gap: break
                alpha = (capture_time-before)/(time-before)
                rvec, _ = cv2.Rodrigues(A[:3, :3].T@T[:3, :3])
                rotation, _ = cv2.Rodrigues(alpha*rvec)
                result = np.eye(4)
                result[:3, :3] = A[:3, :3]@rotation
                result[:3, 3] = (1-alpha)*A[:3, 3]+alpha*T[:3, 3]
                return result
        raise ValueError('No bracketing capture-time flange poses within max_gap')

    def observation_to_base(self, capture_time, point_camera, covariance_camera, T_flange_camera):
        T = camera_pose(self.at(capture_time), T_flange_camera)
        return camera_point_to_base(point_camera, covariance_camera, T)

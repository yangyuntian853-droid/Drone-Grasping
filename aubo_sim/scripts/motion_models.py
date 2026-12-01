"""ROS-independent models for the constrained heave/Rx/Ry platform."""
from collections import deque
import numpy as np


class RidgeVAR:
    """Causal, regularly resampled rolling VAR; CV fallback during warmup."""
    def __init__(self, step=0.02, lags=12, window=400, alpha=0.01):
        self.step, self.lags, self.alpha = step, lags, alpha
        self.samples = deque(maxlen=window)
        self.last = None
        self.fit_time = -np.inf
        self.coef = None

    def update(self, t, y):
        y = np.asarray(y, dtype=float)
        if self.last is not None and t <= self.last[0]:
            return
        if self.last is None:
            self.samples.append((t, y.copy()))
        else:
            t0, y0 = self.last
            if t - t0 > 0.25:
                self.samples.clear()
                self.coef = None
                self.samples.append((t, y.copy()))
            else:
                while self.samples[-1][0] + self.step <= t + 1e-9:
                    ti = self.samples[-1][0] + self.step
                    self.samples.append((ti, y0 + (y-y0)*(ti-t0)/(t-t0)))
        self.last = (t, y.copy())
        if len(self.samples) >= 4*self.lags and t-self.fit_time >= 0.5:
            a = np.array([v for _, v in self.samples])
            self.mean = a.mean(axis=0)
            self.scale = np.maximum(a.std(axis=0), 1e-3)
            a = (a-self.mean)/self.scale
            x = np.array([a[i-self.lags:i].ravel() for i in range(self.lags, len(a))])
            target = a[self.lags:]
            self.coef = np.linalg.solve(x.T@x + self.alpha*np.eye(x.shape[1]), x.T@target)
            self.fit_time = t

    def predict(self, horizon):
        if self.last is None:
            raise ValueError('No measurements')
        horizon = max(0., horizon)
        if self.coef is None:
            if len(self.samples) < 2:
                return self.last[1].copy()
            t0, y0 = self.samples[-2]
            return self.last[1] + (self.last[1]-y0)/max(self.last[0]-t0, 1e-6)*horizon
        hist = [(v-self.mean)/self.scale for _, v in list(self.samples)[-self.lags:]]
        total = horizon + self.last[0]-self.samples[-1][0]
        n = int(np.floor(total/self.step))
        for _ in range(n):
            hist.append(np.array(hist[-self.lags:]).ravel()@self.coef)
        before = hist[-1]
        after = np.array(hist[-self.lags:]).ravel()@self.coef
        return (before+(after-before)*(total/self.step-n))*self.scale+self.mean


class PlatformFilter:
    """Complementary attitude + [heave, velocity, accel bias] KF.

    Assumes R=Rx(roll)Ry(pitch), zero yaw/surge/sway, IMU at rotation pivot.
    External height is required. Raw IMU orientation is deliberately ignored.
    """
    def __init__(self, height_std=0.002, attitude_gain=1.0, heave_accel_std=1.0):
        self.x = np.zeros(3)
        self.P = np.diag([1., 1., .01])
        self.height_var = height_std**2
        # Servo-driven platform acceleration can differ from the raw IMU's
        # discrete samples. Allow height observations to correct that mismatch.
        self.heave_accel_var = heave_accel_std**2
        self.gain = attitude_gain
        self.roll = self.pitch = 0.
        self.ready = False

    def height(self, z):
        k = self.P[:, 0]/(self.P[0, 0]+self.height_var)
        self.x += k*(z-self.x[0])
        h = np.array([1., 0., 0.])
        a = np.eye(3)-np.outer(k, h)
        self.P = a@self.P@a.T + np.outer(k, k)*self.height_var

    def imu(self, gyro, accel, dt):
        accel = np.asarray(accel)
        norm = np.linalg.norm(accel)
        rm = np.arctan2(accel[1], np.hypot(accel[0], accel[2]))
        pm = np.arctan2(-accel[0], accel[2])
        if not self.ready:
            self.roll, self.pitch = rm, pm
            self.ready = True
        else:
            self.roll += (np.cos(self.pitch)*gyro[0]+np.sin(self.pitch)*gyro[2])*dt
            self.pitch += gyro[1]*dt
            if abs(norm-9.80665) < 3.0:
                beta = 1-np.exp(-self.gain*dt)
                self.roll += beta*(rm-self.roll)
                self.pitch += beta*(pm-self.pitch)
        r, p = self.roll, self.pitch
        vertical = np.array([-np.sin(p)*np.cos(r), np.sin(r), np.cos(p)*np.cos(r)])
        az = vertical@accel - 9.80665
        f = np.array([[1., dt, -.5*dt*dt], [0., 1., -dt], [0., 0., 1.]])
        b = np.array([.5*dt*dt, dt, 0.])
        self.x = f@self.x + b*az
        self.P = f@self.P@f.T + np.outer(b, b)*self.heave_accel_var + np.diag([0., 0., 1e-6*dt])
        return np.array([self.x[0], self.roll, self.pitch])

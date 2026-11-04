"""Capture-time filtering; predictions never mutate the stored posterior."""
import numpy as np
from collections import deque
from .geometry import PIVOT, point, tangent


class Estimator:
    def __init__(self, config):
        self.c = config
        self.x = self.P = self.t = None
        self.accepted = self.rejected = 0
        self.acquisition_count = 0
        self.change_candidates = deque(maxlen=3)
        self.recoveries = 0

    def propagate(self, x, P, dt):
        if dt < -1e-9:
            raise ValueError("Cannot propagate backwards")
        x, P = x.copy(), P.copy()
        if self.c.method not in {"ekf", "adaptive"}:
            F = np.eye(4)
            F[:2, 2:] = np.eye(2)*dt
            G = np.vstack([np.eye(2)*dt**2/2, np.eye(2)*dt])
            return F@x, F@P@F.T + G@G.T*4.0
        steps = max(1, int(np.ceil(dt/.02)))
        h = dt/steps
        gL = 9.81/self.c.length
        adaptive = self.c.method == 'adaptive'
        def f(s):
            acceleration = -gL*np.sin(s[0])-self.c.damping*s[1]
            if adaptive:
                return np.array([s[1], acceleration+s[2], -s[2]/.5])
            return np.array([s[1], acceleration])
        for _ in range(steps):
            A = np.array([[0, 1], [-gL*np.cos(x[0]), -self.c.damping]])
            if adaptive:
                A = np.array([[0, 1, 0], [-gL*np.cos(x[0]), -self.c.damping, 1], [0, 0, -2.]])
            F = np.eye(len(x)) + A*h + A@A*h*h/2
            k1 = f(x); k2 = f(x+h*k1/2); k3 = f(x+h*k2/2); k4 = f(x+h*k3)
            x += h*(k1+2*k2+2*k3+k4)/6
            # Angular acceleration spectral density, rad²/s³; bench model tuning.
            Q = .015*np.array([[h**3/3, h*h/2], [h*h/2, h]])
            if adaptive:
                process = np.zeros((3, 3))
                process[:2, :2] = Q
                # Integrated unknown acceleration drive, with decaying forecast.
                drive = np.array([h*h/2, h, 1.])
                Q = process + self.c.disturbance_noise*h*np.outer(drive, drive)
            P = F@P@F.T + Q
        return x, (P+P.T)/2

    def update(self, t, p, R):
        p, R = np.asarray(p), np.asarray(R)
        if (not np.isfinite(t) or p.shape != (2,) or R.shape != (2, 2)
                or not np.all(np.isfinite(p)) or not np.all(np.isfinite(R))
                or not np.allclose(R, R.T) or np.linalg.eigvalsh(R).min() <= 0):
            self.rejected += 1
            return False
        if self.t is not None and t <= self.t:
            self.rejected += 1
            return False
        if self.c.method in {'ekf', 'adaptive'}:
            # Known swing-radius consistency rejects physically implausible
            # detections before they can trigger recovery (including after gaps).
            radial_error = abs(np.linalg.norm(p-PIVOT)-self.c.length)
            if radial_error > max(.025, 4*np.sqrt(np.trace(R))):
                self.change_candidates.clear()
                self.rejected += 1
                return False
        # After a long gap or unexpected contact impulse, reacquire from vision.
        # Do not remain locked forever to an obsolete pendulum phase.
        if self.t is not None and t-self.t > self.c.max_age:
            self.x = self.P = self.t = None
            self.acquisition_count = 0
            self.change_candidates.clear()
        if self.x is None:
            if self.c.method in {"ekf", "adaptive"}:
                theta = np.arctan2(p[0]-PIVOT[0], PIVOT[1]-p[1])
                self.x = np.array([theta, 0.])
                self.P = np.diag([max(float(np.trace(R))/self.c.length**2, 1e-5), 2.])
            else:
                self.x = np.r_[p, [0., 0.]]
                self.P = np.diag([R[0, 0], R[1, 1], 2., 2.])
            if self.c.method == 'adaptive':
                self.x = np.r_[self.x, 0.]
                self.P = np.diag([self.P[0, 0], self.P[1, 1], 4.])
            self.t = t; self.accepted += 1; self.acquisition_count = 1
            return True
        x, P = self.propagate(self.x, self.P, t-self.t)
        if self.c.method in {"ekf", "adaptive"}:
            H = np.zeros((2, len(x)))
            H[:, 0] = tangent(x[0], self.c.length)
            residual = p-point(x[0], self.c.length)
        else:
            H = np.eye(2, 4)
            residual = p-x[:2]
        S = H@P@H.T+R
        if residual@np.linalg.solve(S, residual) > 36:
            if self.c.method in {'ekf', 'adaptive'}:
                theta = np.arctan2(p[0]-PIVOT[0], PIVOT[1]-p[1])
                self.change_candidates.append((t, theta))
                if len(self.change_candidates) == 3:
                    times, angles = np.array(self.change_candidates).T
                    angles = np.unwrap(angles)
                    A = np.column_stack([times-times[-1], np.ones(3)])
                    velocity, angle = np.linalg.lstsq(A, angles, rcond=None)[0]
                    error = np.max(np.abs(A@np.array([velocity, angle])-angles))
                    if 0 < times[-1]-times[0] <= .12 and abs(velocity) < 8 and error < .015:
                        self.x = np.array([angle, velocity])
                        self.P = np.diag([max(np.trace(R)/self.c.length**2, 1e-5), .15])
                        if self.c.method == 'adaptive':
                            self.x = np.r_[self.x, 0.]
                            self.P = np.diag([self.P[0, 0], self.P[1, 1], 4.])
                        self.t = t; self.acquisition_count = 1; self.accepted += 1
                        self.recoveries += 1; self.change_candidates.clear()
                        return True
            self.rejected += 1
            return False
        self.change_candidates.clear()
        K = np.linalg.solve(S, H@P).T
        self.x = x+K@residual
        I = np.eye(len(x))-K@H
        self.P = I@P@I.T+K@R@K.T
        if self.c.method == "reactive":
            self.x[:2] = p
        self.t = t; self.accepted += 1; self.acquisition_count += 1
        return True

    def predict(self, time):
        if self.x is None:
            return None
        dt = max(0., time-self.t)
        if self.c.method == "reactive":
            p = self.x[:2].copy(); v = np.zeros(2)
            cov = self.P[:2, :2] + np.eye(2)*(.25*dt)**2
            theta = np.arctan2(p[0], PIVOT[1]-p[1])
        else:
            x, P = self.propagate(self.x, self.P, dt)
            if self.c.method in {"ekf", "adaptive"}:
                theta = x[0]; p = point(theta, self.c.length)
                v = tangent(theta, self.c.length)*x[1]
                J = tangent(theta, self.c.length)[:, None]
                cov = J@P[:1, :1]@J.T+np.eye(2)*1e-6
            else:
                p, v, cov = x[:2], x[2:], P[:2, :2]
                theta = np.arctan2(p[0], PIVOT[1]-p[1])
        return {"p": p, "v": v, "theta": float(theta), "cov": cov,
                "sigma": float(np.sqrt(max(0., np.linalg.eigvalsh(cov)[-1])))}

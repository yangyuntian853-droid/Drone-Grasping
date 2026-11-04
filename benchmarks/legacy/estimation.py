"""Capture-time filtering; predictions never mutate the stored posterior."""
import numpy as np
from .geometry import PIVOT, point, tangent


class Estimator:
    def __init__(self, config):
        self.c = config
        self.x = self.P = self.t = None
        self.accepted = self.rejected = 0
        self.acquisition_count = 0

    def propagate(self, x, P, dt):
        if dt < -1e-9:
            raise ValueError("Cannot propagate backwards")
        x, P = x.copy(), P.copy()
        if self.c.method != "ekf":
            F = np.eye(4)
            F[:2, 2:] = np.eye(2)*dt
            G = np.vstack([np.eye(2)*dt**2/2, np.eye(2)*dt])
            return F@x, F@P@F.T + G@G.T*4.0
        steps = max(1, int(np.ceil(dt/.02)))
        h = dt/steps
        gL = 9.81/self.c.length
        def f(s):
            return np.array([s[1], -gL*np.sin(s[0])-self.c.damping*s[1]])
        for _ in range(steps):
            A = np.array([[0, 1], [-gL*np.cos(x[0]), -self.c.damping]])
            F = np.eye(2) + A*h + A@A*h*h/2
            k1 = f(x); k2 = f(x+h*k1/2); k3 = f(x+h*k2/2); k4 = f(x+h*k3)
            x += h*(k1+2*k2+2*k3+k4)/6
            # Angular acceleration spectral density, rad²/s³; bench model tuning.
            Q = .015*np.array([[h**3/3, h*h/2], [h*h/2, h]])
            P = F@P@F.T + Q
        return x, (P+P.T)/2

    def update(self, t, p, R):
        p, R = np.asarray(p), np.asarray(R)
        if not np.all(np.isfinite(p)) or not np.all(np.isfinite(R)):
            self.rejected += 1
            return False
        if self.t is not None and t <= self.t:
            self.rejected += 1
            return False
        # After a long gap or unexpected contact impulse, reacquire from vision.
        # Do not remain locked forever to an obsolete pendulum phase.
        if self.t is not None and t-self.t > self.c.max_age:
            self.x = self.P = self.t = None
            self.acquisition_count = 0
        if self.x is None:
            if self.c.method == "ekf":
                theta = np.arctan2(p[0]-PIVOT[0], PIVOT[1]-p[1])
                self.x = np.array([theta, 0.])
                self.P = np.diag([max(float(np.trace(R))/self.c.length**2, 1e-5), 2.])
            else:
                self.x = np.r_[p, [0., 0.]]
                self.P = np.diag([R[0, 0], R[1, 1], 2., 2.])
            self.t = t; self.accepted += 1; self.acquisition_count = 1
            return True
        x, P = self.propagate(self.x, self.P, t-self.t)
        if self.c.method == "ekf":
            H = np.column_stack([tangent(x[0], self.c.length), np.zeros(2)])
            residual = p-point(x[0], self.c.length)
        else:
            H = np.eye(2, 4)
            residual = p-x[:2]
        S = H@P@H.T+R
        if residual@np.linalg.solve(S, residual) > 36:
            self.rejected += 1
            return False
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
            if self.c.method == "ekf":
                theta = x[0]; p = point(theta, self.c.length)
                v = tangent(theta, self.c.length)*x[1]
                J = tangent(theta, self.c.length)[:, None]
                cov = J@P[:1, :1]@J.T+np.eye(2)*1e-6
            else:
                p, v, cov = x[:2], x[2:], P[:2, :2]
                theta = np.arctan2(p[0], PIVOT[1]-p[1])
        return {"p": p, "v": v, "theta": float(theta), "cov": cov,
                "sigma": float(np.sqrt(max(0., np.linalg.eigvalsh(cov)[-1])))}

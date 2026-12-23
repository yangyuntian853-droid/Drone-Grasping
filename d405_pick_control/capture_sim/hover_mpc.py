"""Joint MPC with an 80 mm hover default."""

from dataclasses import dataclass
from time import perf_counter

import cv2
import numpy as np

from .moving_board import HoverIntercept
from .dynamic_mpc import FACETS


STEPS = 10
PLAN_BUDGET = .025
# Four signed rows and their negatives bound the 1-norm, hence also the 2-norm.
DIRECTIONS = np.array([[1., y, z] for y in (-1., 1.) for z in (-1., 1.)])


def rotation_delta(goal, pose):
    return cv2.Rodrigues(goal[:3, :3] @ pose[:3, :3].T)[0].ravel()


class ArmModel:
    """Identify the six revolute axes at rest using controller FK queries only."""

    def __init__(self, home, fk):
        self.home = home.copy()
        self.pose = fk(home)
        self.axes = np.empty((6, 3))
        self.points = np.empty((6, 3))
        eps = .01
        for i, delta in enumerate(eps * np.eye(6)):
            plus, minus = fk(home + delta), fk(home - delta)
            axis = rotation_delta(plus, minus) / (2 * eps)
            norm = np.linalg.norm(axis)
            if not .99 < norm < 1.01:
                raise RuntimeError(f"MPC 无法校验 J{i+1} 的旋转轴。")
            axis /= norm
            derivative = (plus[:3, 3] - minus[:3, 3]) / (2 * np.sin(eps))
            self.axes[i] = axis
            self.points[i] = self.pose[:3, 3] + np.cross(axis, derivative)
        # Reject mismatched angle conventions before opening the runtime.
        probe = home + np.array([.02, -.03, .02, .03, -.02, .01])
        self.check(probe, fk(probe))

    def at(self, joints):
        # Product of rotations about fixed lines in the base frame at home.
        r, t = np.eye(3), np.zeros(3)
        axes, points = np.empty_like(self.axes), np.empty_like(self.points)
        for i, angle in enumerate(joints - self.home):
            axes[i], points[i] = r @ self.axes[i], t + r @ self.points[i]
            turn = cv2.Rodrigues(angle * self.axes[i])[0]
            t += r @ (self.points[i] - turn @ self.points[i])
            r = r @ turn
        pose = self.pose.copy()
        pose[:3, :3] = r @ self.pose[:3, :3]
        pose[:3, 3] = t + r @ self.pose[:3, 3]
        jacobian = np.column_stack((np.cross(axes, pose[:3, 3] - points), axes)).T
        return pose, jacobian

    def check(self, joints, measured):
        pose, _ = self.at(joints)
        if (not np.isfinite(pose).all() or np.linalg.norm(pose[:3, 3] - measured[:3, 3]) > .001
                or np.linalg.norm(rotation_delta(pose, measured)) > .005):
            raise RuntimeError("MPC 运动学模型与法兰反馈不一致，已中断。")


@dataclass(frozen=True)
class Step:
    joints: np.ndarray
    pose: np.ndarray
    milliseconds: float
    iterations: int


class HoverMPC:
    """Condensed QP over ten joint velocities. Differences give acceleration and jerk."""

    def __init__(self, model, dt, minimum, maximum, speed, *, fast=False):
        try:
            import osqp
            from scipy import sparse
        except ImportError as error:
            raise RuntimeError("MPC 需要 OSQP 1.x 和 SciPy，请安装项目的 mpc 依赖。") from error
        self.osqp, self.sparse = osqp, sparse
        # Backend discovery probes optional modules on disk. Do it once
        # during preparation, not on the time-critical path of every solve.
        self.algebra = osqp.default_algebra()
        self.model, self.dt = model, dt
        self.zone = None
        self.dynamic = None
        self.minimum, self.maximum = minimum.copy(), maximum.copy()
        self.speed = np.minimum(speed * .85, .135 if fast else .115)
        # Keep both profiles inside the independent nonlinear first-step checks.
        self.linear_limit, self.angular_limit = (.024, .125) if fast else (.021, .105)
        self.horizon = dt * STEPS
        self.eye = np.eye(STEPS * 6)
        self.delta = self.eye - np.eye(STEPS * 6, k=-6)
        self.second = self.delta @ self.delta
        self.integral = dt * np.kron(np.tril(np.ones((STEPS, STEPS))), np.eye(6))
        self.steps_eye = np.eye(STEPS)
        self.directions = np.kron(np.eye(2), DIRECTIONS)
        self.facets = np.kron(np.eye(2), FACETS)
        self.cart_limit = dt * np.tile([.085]*4 + [.45]*4, STEPS)
        self.polytope = np.vstack((self.eye, self.delta, self.second, self.integral))
        self.warm = None

    def solve(self, q, velocity, acceleration, board, now):
        started = perf_counter()
        pose, jac = self.model.at(q)
        dt = self.dt
        desired, speeds, normals, gaps = [], [], [], []
        # Only adaptive spans are planned one period ahead. Account for
        # that latency in the reference, never in the freshness guard.
        confidence = getattr(board, "translation_confidence", None)
        ahead = dt if confidence is not None else 0.
        current, axis = board.forecast(now, ahead) if ahead else board.predict(now)

        def hover_reference(target, normal):
            if self.zone is not None:
                target = self.zone.project(target, pose)
            return HoverIntercept.hover(target, normal)

        hover = previous_hover = hover_reference(current, axis)
        # Limit the influence of a distant goal. A poor fit disables future drift.
        error = np.r_[hover[:3, 3] - pose[:3, 3], rotation_delta(hover, pose)]
        error /= max(1., np.linalg.norm(error[:3]) / .022, np.linalg.norm(error[3:]) / .12)
        predict = board.position_error <= .004 and board.angle_error <= np.deg2rad(3)
        for i in range(1, STEPS + 1):
            target, normal = board.forecast(now, i * dt + ahead) if predict else (current, axis)
            future = hover_reference(target, normal)
            desired.append(error + np.r_[future[:3, 3] - hover[:3, 3], rotation_delta(future, hover)])
            if self.zone is not None:
                # Differentiate the projected references. Using the raw board
                # twist here would reintroduce motion inside the dead band.
                speeds.append(np.r_[future[:3, 3] - previous_hover[:3, 3],
                                    rotation_delta(future, previous_hover)] / dt)
                previous_hover = future
            else:
                linear = board.velocity + np.cross(board.omega, normal * HoverIntercept.GAP)
                speeds.append(np.r_[linear, board.omega] if predict else np.zeros(6))
            normals.append(normal)
            gaps.append((pose[:3, 3] - target[:3, 3]) @ normal)

        # Each row block maps joint velocities to predicted base-frame tool twists.
        task = np.kron(self.steps_eye, jac)
        displacement = task @ self.integral
        prior = np.zeros(STEPS * 6)
        prior[:6] = velocity
        prior2 = self.delta @ prior
        prior2[:6] += dt * acceleration
        # For reliable motion near hover, favor position over a lagging
        # velocity fit. Far approaches and the original modes keep their costs.
        distance = np.linalg.norm(hover[:3, 3] - pose[:3, 3])
        track = (confidence or 0.) * np.clip((.025-distance)/.015, 0., 1.)
        pose_scale = np.tile([.012-.006*track]*3 + [.07]*3, STEPS)
        speed_scale = np.tile([.035+.020*track]*3 + [.20]*3, STEPS)
        speed = self.speed
        floor = .058
        if self.dynamic is not None:
            caps, speed, quality = self.dynamic.limits(
                pose, jac, q, velocity, board, gaps, self.minimum, self.maximum, self.speed, floor=floor)
            # Give projected position and twist more weight during catch-up.
            # Reduce demand on poor fits rather than rescaling the solved joints.
            pose_scale *= .72
            speed_scale *= .75 * quality
            desired = np.asarray(desired) * quality**2
            speeds = np.asarray(speeds) * quality
        blocks = ((displacement, np.ravel(desired), pose_scale),
                  (task, np.ravel(speeds), speed_scale),
                  (self.eye, np.zeros_like(prior), .24),
                  (self.delta, prior, .45 * dt),
                  (self.second, prior2, 6. * dt**2))
        H, f = np.zeros_like(self.eye), np.zeros_like(prior)
        for matrix, rhs, scale in blocks:
            weighted = matrix / np.square(scale if np.isscalar(scale) else scale[:, None])
            H += matrix.T @ weighted
            f -= weighted.T @ rhs

        signed = np.kron(self.steps_eye, self.directions @ jac)
        cart = np.tile([self.linear_limit]*4 + [self.angular_limit]*4, STEPS)
        cart_delta = signed @ self.delta
        cart_prior = signed @ prior
        cart_limit = self.cart_limit
        if self.dynamic is not None:
            # Only change the velocity facets. Acceleration still uses all
            # original signed rows, and both independent FK guards remain.
            signed = np.kron(self.steps_eye, self.facets @ jac)
            cart = np.tile(np.repeat(caps, len(FACETS)), STEPS)
        gap_rows = np.einsum("ij,ijk->ik", normals, displacement.reshape(STEPS, 6, -1)[:, :3])
        limit = np.tile(speed, STEPS)
        A = np.vstack((self.polytope, signed, cart_delta, gap_rows))
        lower = np.r_[-limit, prior - .44*dt, prior2 - 6.*dt**2, np.tile(self.minimum-q, STEPS),
                      -cart, cart_prior-cart_limit, floor-np.asarray(gaps)]
        upper = np.r_[limit, prior + .44*dt, prior2 + 6.*dt**2, np.tile(self.maximum-q, STEPS),
                      cart, cart_prior+cart_limit, np.full(STEPS, np.inf)]
        if not all(np.isfinite(x).all() for x in (A, H, f, lower, upper[:-STEPS])):
            raise RuntimeError("MPC 输入无效，已中断。")
        solver = self.osqp.OSQP(algebra=self.algebra)
        solver.setup(P=self.sparse.csc_matrix(np.triu(H)), q=f, A=self.sparse.csc_matrix(A),
                     l=lower, u=upper, verbose=False, eps_abs=2e-5, eps_rel=1e-4,
                     max_iter=1600, adaptive_rho_interval=25, time_limit=.014, check_termination=10)
        if self.warm is not None:
            solver.warm_start(x=self.warm[0], y=self.warm[1])
        result = solver.solve(raise_error=False)
        if result.info.status != "solved":
            raise RuntimeError(f"MPC 未获得可行解（{result.info.status}），已停止跟随。")
        x = result.x
        values = A @ x
        if (not np.isfinite(values).all() or np.any(values < lower - 5e-5)
                or np.any(values > upper + 5e-5)):
            raise RuntimeError("MPC 预测轨迹未通过约束复核。")
        self.warm = (np.r_[x[6:], x[-6:]], result.y.copy())
        joints = q + dt * x[:6]
        command, _ = self.model.at(joints)
        if (np.linalg.norm(command[:3, 3] - pose[:3, 3]) > .025 * dt
                or np.linalg.norm(rotation_delta(command, pose)) > .14 * dt):
            raise RuntimeError("MPC 首步法兰位移或转角超限。")
        elapsed = perf_counter() - started
        if elapsed > PLAN_BUDGET:
            raise RuntimeError(f"MPC 求解超过 {PLAN_BUDGET*1000:.0f} ms 预算，已中断。")
        if self.dynamic is not None:
            self.dynamic.metrics.update(
                planned_linear=round(float(np.linalg.norm(command[:3, 3]-pose[:3, 3]))*1000/dt, 2),
                planned_angular=round(float(np.rad2deg(np.linalg.norm(rotation_delta(command, pose))))/dt, 2))
        return Step(joints, command, elapsed * 1000, result.info.iter)

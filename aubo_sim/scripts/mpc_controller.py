"""Linearized task-space MPC with velocity inputs and an OSQP constrained QP."""
from time import perf_counter

import numpy as np
from scipy import sparse
import osqp


class MotionMPC:
    def __init__(self, steps=10, step=0.02, acceleration=10.0):
        if steps < 2 or step <= 0 or acceleration <= 0:
            raise ValueError('MPC horizon and acceleration must be positive')
        self.steps = steps
        self.step = step
        self.acceleration = acceleration
        self.integration = np.kron(np.tril(np.ones((steps, steps))), np.eye(6))*step
        self.difference = np.eye(steps*6)-np.eye(steps*6, k=-6)
        self.constraints = np.vstack((np.eye(steps*6), self.difference, self.integration))
        self.sparse_constraints = sparse.csc_matrix(self.constraints)
        self.solver = None
        self.previous = np.zeros(steps*6)
        self.diagnostics = [0., 0., 0., 0., 0.]

    def solve(self, jacobian, errors, position, velocity, limits, control_step):
        start = perf_counter()
        position, velocity, limits = map(np.asarray, (position, velocity, limits))
        if (jacobian.shape != (6,6) or np.asarray(errors).shape != (self.steps,6) or
                not all(np.all(np.isfinite(v)) for v in (jacobian, errors, position, velocity))):
            raise ValueError('Invalid MPC inputs')
        speed = limits[:,2]
        velocity = np.clip(velocity, -speed, speed)
        response = np.kron(np.eye(self.steps), jacobian)@self.integration
        task_weight = np.diag([100.,100.,100.,100.,100.,100.])
        weights = np.tile(np.diag(task_weight), self.steps)
        previous_velocity = np.r_[velocity, np.zeros((self.steps-1)*6)]
        reference_velocity = np.gradient(np.asarray(errors),self.step,axis=0)
        inverse = jacobian.T@np.linalg.solve(jacobian@jacobian.T+.0025*np.eye(6),np.eye(6))
        reference_joint_velocity = (reference_velocity@inverse.T).ravel()
        velocity_cost = .5*np.eye(self.steps*6)
        hessian = (response.T@(weights[:,None]*response) +
                   velocity_cost + .01*self.difference.T@self.difference)
        linear = (-response.T@(weights*np.asarray(errors).ravel()) - velocity_cost@reference_joint_velocity -
                  .01*self.difference.T@previous_velocity)
        acceleration_bounds = np.full(self.steps*6, self.acceleration*self.step)
        acceleration_bounds[:6] = self.acceleration*control_step
        lower = np.r_[np.tile(-speed,self.steps), previous_velocity-acceleration_bounds,
                      np.tile(limits[:,0]-position,self.steps)]
        upper = np.r_[np.tile(speed,self.steps), previous_velocity+acceleration_bounds,
                      np.tile(limits[:,1]-position,self.steps)]
        if self.solver is None:
            rows, columns = np.triu_indices(self.steps*6)
            quadratic = sparse.csc_matrix((hessian[rows,columns],(rows,columns)),shape=hessian.shape)
            self.hessian_rows = quadratic.indices.copy()
            self.hessian_columns = np.repeat(np.arange(self.steps*6),np.diff(quadratic.indptr))
            self.solver = osqp.OSQP()
            self.solver.setup(P=quadratic,q=linear,A=self.sparse_constraints,l=lower,u=upper,
                              verbose=False,eps_abs=1e-5,eps_rel=1e-5,max_iter=1500,
                              warm_starting=True,polishing=False,time_limit=.006)
        else:
            self.solver.update(Px=hessian[self.hessian_rows,self.hessian_columns],q=linear,l=lower,u=upper)
        self.solver.warm_start(x=self.previous)
        result = self.solver.solve(raise_error=False)
        solution = result.x
        primal_residual, dual_residual = result.info.prim_res, result.info.dual_res
        valid = (result.info.status_val in (1,2) and solution is not None and
                 np.all(np.isfinite(solution)) and max(primal_residual,dual_residual)<5e-4)
        self.diagnostics = [(perf_counter()-start)*1000, primal_residual,
                            dual_residual, float(result.info.iter), float(not valid)]
        if not valid:
            return None
        # Remove numerical tolerance from the command actually applied.
        first_lower = np.maximum(-speed, velocity-self.acceleration*control_step)
        first_upper = np.minimum(speed, velocity+self.acceleration*control_step)
        first_lower = np.maximum(first_lower,(limits[:,0]-position)/self.step)
        first_upper = np.minimum(first_upper,(limits[:,1]-position)/self.step)
        if np.any(first_lower > first_upper):
            self.diagnostics[-1] = 1.
            return None
        result = np.clip(solution[:6],first_lower,first_upper)
        self.previous = np.r_[solution[6:],solution[-6:]]
        return result

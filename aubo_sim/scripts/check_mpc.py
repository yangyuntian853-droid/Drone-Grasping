#!/usr/bin/env python3
"""Numerical regression checks for MPC optimality and active constraints."""
import numpy as np
from mpc_controller import MotionMPC


def main():
    limits = np.tile([-1.,1.,2.],(6,1))
    model = MotionMPC(steps=10)
    reference = np.tile([.003,-.002,.001,.002,0.,-.001],(10,1))
    result = model.solve(np.eye(6),reference,np.zeros(6),np.zeros(6),limits,.01)
    assert result is not None, model.diagnostics
    assert np.max(np.abs(result)) <= .1+1e-9
    assert np.dot(result,reference[0])>0
    constrained = MotionMPC(steps=10,acceleration=2.)
    result = constrained.solve(np.eye(6),np.ones((10,6))*10,
                               np.zeros(6),np.zeros(6),limits,.01)
    # An unconverged solve must request fallback, never supply an unsafe action.
    if result is not None:
        assert np.max(np.abs(result)) <= .02+1e-9
    boundary = MotionMPC(steps=10)
    q = np.full(6,.999)
    result = boundary.solve(np.eye(6),np.ones((10,6)),q,np.zeros(6),limits,.01)
    if result is not None:
        assert np.all(q+.02*result <= 1.+1e-9)
    # With very loose limits the QP must reproduce its analytical unconstrained optimum.
    analytic = MotionMPC(steps=10,acceleration=1e6)
    wide = np.tile([-100.,100.,100.],(6,1))
    answer = analytic.solve(np.eye(6),reference,np.zeros(6),np.zeros(6),wide,.01)
    weights = np.full(60,100.)
    response = analytic.integration
    hessian = response.T@(weights[:,None]*response)+.5*np.eye(60)+.01*analytic.difference.T@analytic.difference
    expected = np.linalg.solve(hessian,response.T@(weights*reference.ravel()))[:6]
    assert answer is not None, analytic.diagnostics
    np.testing.assert_allclose(answer,expected,atol=.002)
    print('MPC checks passed',model.diagnostics)


if __name__=='__main__':
    main()

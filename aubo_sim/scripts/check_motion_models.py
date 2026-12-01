#!/usr/bin/env python3
"""Deterministic numerical checks, no ROS or simulation process required."""
import numpy as np
from motion_models import RidgeVAR, PlatformFilter


def main():
    rng = np.random.default_rng(7)
    model = RidgeVAR()
    filt = PlatformFilter()
    ridge_errors, cv_errors, state_errors = [], [], []
    pending = []
    previous = None
    dt = .01
    def truth(t):
        return np.array([.08*np.sin(t)+.025*np.sin(2.3*t),
                         .09*np.sin(t+.5), .06*np.sin(1.7*t)])
    for i in range(6000):
        t = i*dt
        y = truth(t)
        model.update(t, y)
        if t > 10:
            predicted = model.predict(.1)
            cv = y+(y-previous)/dt*.1
            ridge_errors.append(predicted-truth(t+.1))
            cv_errors.append(cv-truth(t+.1))
        previous = y
        z, r, p = y
        rd, pd = .09*np.cos(t+.5), .06*1.7*np.cos(1.7*t)
        az = -.08*np.sin(t)-.025*2.3**2*np.sin(2.3*t)
        vertical = np.array([-np.sin(p)*np.cos(r), np.sin(r), np.cos(p)*np.cos(r)])
        accel = vertical*(9.80665+az)+rng.normal(0,.02,3)+np.array([0,0,.01])
        gyro = np.array([np.cos(p)*rd,pd,np.sin(p)*rd])+rng.normal(0,.0005,3)
        if i%5 == 0:
            filt.height(z+rng.normal(0,.002))
        state = filt.imu(gyro,accel,dt)
        if t > 10:
            state_errors.append(state-y)
    rms = lambda x: np.sqrt(np.mean(np.array(x)**2,axis=0))
    a,b,c = rms(ridge_errors),rms(cv_errors),rms(state_errors)
    print('100 ms Ridge RMSE [m,rad,rad]:',a)
    print('100 ms CV RMSE [m,rad,rad]:',b)
    print('Fusion RMSE [m,rad,rad]:',c)
    assert np.all(a < b), (a,b)
    assert c[0]<.005 and np.all(c[1:]<.005), c
    old = len(model.samples)
    model.update(t, [999,999,999])
    assert len(model.samples)==old
    print('PASS: causal sampling, duplicate rejection, prediction and fusion')


if __name__=='__main__':
    main()

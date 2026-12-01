#!/usr/bin/env python3
"""Train a 39-64-15 MLP on causal synthetic wave residuals, split by episode.

Only past noisy observations enter features. Future analytic positions are
offline labels. Validation seeds select blend factors, test seeds are untouched.
"""
import argparse
import json
from pathlib import Path

import numpy as np

from motion_models import RidgeVAR, PlatformFilter

HORIZONS = np.array([.02, .05, .10, .15, .20])


def episode(seed):
    rng = np.random.default_rng(seed)
    period = rng.uniform(4., 9.)
    frequencies = np.linspace(.45, 3.5, 32)
    weights = np.sqrt(frequencies**-5 * np.exp(-1.25*frequencies**-4))
    weights /= weights.sum()
    phases = rng.uniform(0, 2*np.pi, 32)
    if seed % 2:
        frequencies = np.array([1., 1.73, 2.91])
        weights = np.array([1., .45, .22])/1.67
        phases = rng.uniform(0, 2*np.pi, 3)
    omega = 2*np.pi/period * frequencies
    amplitude = rng.uniform([.08, .04, .04], [.30, .24, .24])
    # Independent axis phases cover both shared irregular seas and the legacy
    # multisine generator, whose three axes use different phase per component.
    angles = rng.uniform(0.,2*np.pi,(len(frequencies),3))
    times = np.arange(0., 40.3, .01)
    # Servo phase and amplitude response to each frequency, with smooth startup.
    angle = times[:, None, None]*omega[None, :, None]+angles[None, :, :] - np.arctan(omega[None,:,None]/10.)
    gain = 1./np.sqrt(1.+(omega/10.)**2)
    q = np.sum(np.sin(angle)*(weights*gain)[None,:,None],axis=1)*amplitude
    ramp = .5-.5*np.cos(np.pi*np.minimum(times/8., 1.))
    q *= ramp[:,None]
    velocity = np.gradient(q, .01, axis=0)
    acceleration = np.gradient(velocity, .01, axis=0)
    filt = PlatformFilter()
    ridge = RidgeVAR()
    features, targets, baselines, scales = [], [], [], []
    for index, t in enumerate(times):
        z, roll, pitch = q[index]
        if index % 5 == 0:
            filt.height(z+rng.normal(0, .002))
        vertical = np.array([-np.sin(pitch)*np.cos(roll), np.sin(roll), np.cos(pitch)*np.cos(roll)])
        accel = vertical*(9.80665+acceleration[index,0])+rng.normal(0,.02,3)+[0,0,.01]
        gyro = np.array([np.cos(pitch)*velocity[index,1], velocity[index,2], np.sin(pitch)*velocity[index,1]])
        gyro += rng.normal(0,.0005,3)+[.0002,-.0002,0]
        ridge.update(t, filt.imu(gyro, accel, .01))
        if t < 10. or t > 39.9 or index % 5 or ridge.coef is None:
            continue
        history = np.array([v for _, v in list(ridge.samples)[-ridge.lags:]])
        history = (history-ridge.last[1])/ridge.scale
        prediction = np.array([ridge.predict(h) for h in HORIZONS])
        future = np.array([[np.interp(t+h,times,q[:,axis]) for axis in range(3)] for h in HORIZONS])
        for h, p in enumerate(prediction):
            features.append(np.r_[history.ravel(), (p-ridge.last[1])/ridge.scale])
            # All output heads get labels, each sample identifies its horizon via
            # the baseline displacement, with masked training for its own head.
            targets.append((h,(future[h]-p)/ridge.scale))
            baselines.append(future[h]-p)
            scales.append(ridge.scale.copy())
    return np.array(features), targets, np.array(baselines), np.array(scales)


def dataset(seeds):
    rows = [episode(seed) for seed in seeds]
    x = np.vstack([r[0] for r in rows])
    heads = np.array([h for r in rows for h,_ in r[1]])
    y = np.array([v for r in rows for _,v in r[1]])
    return x, heads, y, np.vstack([r[2] for r in rows]), np.vstack([r[3] for r in rows])


def recorded_episode(path):
    with np.load(path, allow_pickle=False) as data:
        states, truth = data['state'], data['joint']
    ridge = RidgeVAR()
    features, heads, targets, errors, scales = [], [], [], [], []
    last_t = -1.
    for row in states:
        t = row[1]
        ridge.update(t,row[2:5])
        if t<10 or t>truth[-1,1]-.21 or t-last_t<.0499 or ridge.coef is None:
            continue
        last_t = t
        history = np.array([v for _,v in list(ridge.samples)[-ridge.lags:]])
        history = (history-ridge.last[1])/ridge.scale
        for h,horizon in enumerate(HORIZONS):
            baseline = ridge.predict(horizon)
            actual = np.array([np.interp(t+horizon,truth[:,1],truth[:,i]) for i in (2,3,4)])
            error = actual-baseline
            features.append(np.r_[history.ravel(),(baseline-ridge.last[1])/ridge.scale])
            heads.append(h)
            targets.append(error/ridge.scale)
            errors.append(error)
            scales.append(ridge.scale.copy())
    return tuple(np.array(v) for v in (features,heads,targets,errors,scales))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--report', type=Path, required=True)
    parser.add_argument('--recording', type=Path, action='append', default=[])
    parser.add_argument('--validation-recording', type=Path, action='append', default=[])
    args = parser.parse_args()
    x, heads, y, _, _ = dataset(range(100,112))
    for recording in args.recording:
        rx,rh,ry,_,_ = recorded_episode(recording)
        x = np.vstack((x,np.tile(rx,(10,1))))
        heads = np.r_[heads,np.tile(rh,10)]
        y = np.vstack((y,np.tile(ry,(10,1))))
    validation = dataset(range(200,204))
    for recording in args.validation_recording:
        values = recorded_episode(recording)
        validation = tuple(np.concatenate((old,np.tile(new,(5,1)) if new.ndim==2 else np.tile(new,5)))
                           for old,new in zip(validation,values))
    test = dataset(range(300,304))
    mean, scale = x.mean(axis=0), np.maximum(x.std(axis=0), .05)
    x = (x-mean)/scale
    rng = np.random.default_rng(19)
    weights = [rng.normal(0, .08, (39,64)), np.zeros(64),
               rng.normal(0,.01,(64,15)), np.zeros(15)]
    moments = [np.zeros_like(w) for w in weights]
    variances = [np.zeros_like(w) for w in weights]
    best_loss = float('inf')
    best_weights = None
    step = 0
    vx, vh, vy, _, _ = validation
    vx = (vx-mean)/scale
    for epoch in range(80):
        for ids in np.array_split(rng.permutation(len(x)), max(1,len(x)//512)):
            w1,b1,w2,b2 = weights
            hidden = np.tanh(x[ids]@w1+b1)
            output = (hidden@w2+b2).reshape(-1,5,3)
            gradient = np.zeros_like(output)
            gradient[np.arange(len(ids)),heads[ids]] = 2*(output[np.arange(len(ids)),heads[ids]]-y[ids])/(3*len(ids))
            gradient = gradient.reshape(-1,15)
            dh = (gradient@w2.T)*(1-hidden**2)
            gradients = [x[ids].T@dh+1e-5*w1, dh.sum(axis=0), hidden.T@gradient+1e-5*w2, gradient.sum(axis=0)]
            step += 1
            for i,g in enumerate(gradients):
                moments[i] = .9*moments[i]+.1*g
                variances[i] = .999*variances[i]+.001*g*g
                weights[i] -= .001*(moments[i]/(1-.9**step))/(np.sqrt(variances[i]/(1-.999**step))+1e-8)
        w1,b1,w2,b2 = weights
        output = (np.tanh(vx@w1+b1)@w2+b2).reshape(-1,5,3)[np.arange(len(vx)),vh]
        loss = np.mean((output-vy)**2)
        if loss < best_loss:
            best_loss = loss
            best_weights = [w.copy() for w in weights]
        if epoch % 10 == 0:
            print('epoch',epoch,'validation loss',loss,flush=True)
    w1,b1,w2,b2 = best_weights
    def residual(data):
        xx,hh,_,_,_ = data
        output = (np.tanh(((xx-mean)/scale)@w1+b1)@w2+b2).reshape(-1,5,3)
        return np.clip(output[np.arange(len(xx)),hh],-.25,.25)
    vr = residual(validation)
    blend = np.zeros((5,3))
    for h in range(5):
        mask = vh == h
        for axis in range(3):
            errors = [np.mean((vy[mask,axis]-g*vr[mask,axis])**2) for g in [0.,.25,.5,1.]]
            blend[h,axis] = [0.,.25,.5,1.][int(np.argmin(errors))]
    args.output.parent.mkdir(parents=True,exist_ok=True)
    np.savez(args.output, version=1,horizons=HORIZONS,w1=w1,b1=b1,w2=w2,b2=b2,
             feature_mean=mean,feature_scale=scale,blend=blend)
    tx,th,ty,base,unit = test
    corrected = base-residual(test)*blend[th]*unit
    report = dict(train_seeds=list(range(100,112)),validation_seeds=list(range(200,204)),
                  test_seeds=list(range(300,304)),training_recordings=[p.name for p in args.recording],
                  validation_recordings=[p.name for p in args.validation_recording],blend=blend.tolist(),test=[])
    for h in range(5):
        mask = th == h
        report['test'].append(dict(horizon_ms=HORIZONS[h]*1000,
            ridge_rmse=np.sqrt(np.mean(base[mask]**2,axis=0)).tolist(),
            hybrid_rmse=np.sqrt(np.mean(corrected[mask]**2,axis=0)).tolist()))
    args.report.write_text(json.dumps(report,indent=2)+'\n')
    print(json.dumps(report),flush=True)


if __name__ == '__main__':
    main()

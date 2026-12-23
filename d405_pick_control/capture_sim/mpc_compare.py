"""Repeatable same-input comparison. No camera, robot SDK or I/O commands."""
import json
from pathlib import Path

import cv2
import numpy as np

from .adaptive_mpc import AdaptiveForecast, JointSpline, SUBSTEPS
from .hover_mpc import ArmModel, HoverMPC
from .moving_board import MovingBoard
from .mpc_replay import i16_fk

DT = .060
TRACE = Path("outputs/d405/mpc-compare.json")


def offset(t):
    return .012 * np.sin(1.1 * max(0., t - 6.))


def compare():
    initial = np.array([.1, -.4, 1.2, -.5, 1.1, .3])
    home = i16_fk(initial)
    normal = np.array([0., 0., 1.])
    rng = np.random.default_rng(987)
    board = MovingBoard()
    forecast = AdaptiveForecast()
    spline = JointSpline(initial)
    states = [(initial, np.zeros(6), np.zeros(6)) for _ in range(2)]
    solvers = [HoverMPC(ArmModel(initial, i16_fk), DT, np.full(6, -2.), np.full(6, 2.),
                        np.full(6, .20)) for _ in states]
    rows = []
    previous = initial
    for i in range(-7, 300):
        t = i*DT
        target = home.copy()
        target[:3, 3] += [offset(t), 0., -.080]
        target[:3, 3] += rng.normal(0., .0005, 3)
        rot = cv2.Rodrigues(rng.normal(0., np.deg2rad(.3), 3))[0]
        target[:3, :3] = rot @ home[:3, :3]
        if not board.update((t, target, rot @ normal, .175)):
            raise ValueError("Invalid synthetic fit")
        if i < 0:
            continue
        # Simulate one cycle of pipelining for the dual-rate branch.
        row = [t+.03+DT, offset(t+.03+DT)*1000]
        for j, solver in enumerate(solvers):
            q, v, a = states[j]
            data = forecast.update(board) if j else board
            step = solver.solve(q, v, a, data, t+.03+j*DT)
            vel = (step.joints-q)/DT
            states[j] = (step.joints, vel, (vel-v)/DT)
            if j:
                command = previous
                previous = spline.span(step.joints)[SUBSTEPS-1]
            else:
                command = step.joints
            xyz = (i16_fk(command)[:3, 3]-home[:3, 3])*1000
            row.extend([xyz[0], np.linalg.norm(xyz - [row[1], 0., 0.]), *xyz[1:]])
        rows.append(row)
    data = np.array(rows)
    static = (data[:, 0] >= 1.) & (data[:, 0] < 6.)
    moving = data[:, 0] >= 6.
    metrics = []
    for col in (2, 6):
        speeds = np.diff(data[static][:, [col, col+2, col+3]], axis=0) / DT
        metrics.append(dict(speed=round(float(np.sqrt(np.mean(np.sum(speeds**2, axis=1)))), 2),
                            error=round(float(np.sqrt(np.mean(data[moving, col+1]**2))), 2)))
    return dict(samples=data[:, [0, 1, 2, 6]].round(4).tolist(), metrics=metrics)


if __name__ == "__main__":
    result = compare()
    TRACE.parent.mkdir(parents=True, exist_ok=True)
    TRACE.write_text(json.dumps(result, allow_nan=False), encoding="utf8")
    print(TRACE, result["metrics"])

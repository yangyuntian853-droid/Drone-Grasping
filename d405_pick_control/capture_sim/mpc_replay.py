"""Generate a hardware-free MPC trace with a simulated i16 and ideal ServoJ tracking."""

import json
from pathlib import Path

import cv2
import numpy as np

from .aubo_calibration import flange_transform
from .hover_mpc import ArmModel, HoverMPC
from .moving_board import MovingBoard, HoverIntercept


MODEL = json.loads((Path(__file__).parent / "models/aubo_i16.json").read_text(encoding="utf8"))
TRACE = Path("outputs/d405/mpc-replay.json")


def i16_fk(joints):
    pose = np.eye(4)
    for angle, spec in zip(joints, MODEL["joints"], strict=True):
        origin = spec["origin"]
        fixed = flange_transform(np.fromstring(origin["xyz"] + " " + origin["rpy"], sep=" "))
        pose = pose @ fixed
        pose[:3, :3] = pose[:3, :3] @ cv2.Rodrigues(angle * np.fromstring(spec["axis"], sep=" "))[0]
    return pose


def simulate():
    dt = .060
    q = np.array([.1, -.4, 1.2, -.5, 1.1, .3])
    model = ArmModel(q, i16_fk)
    solver = HoverMPC(model, dt, np.full(6, -5.), np.full(6, 5.), np.full(6, .2))
    start = i16_fk(q)
    v = a = np.zeros(6)
    normal = np.array([0., 0., 1.])
    moving = MovingBoard()
    rows = []
    for i in range(-7, 400):
        t = i * dt
        target = start.copy()
        target[:3, 3] += [.005 + .014 * np.sin(.65 * max(0., t - 11.)), 0., -.22]
        if not moving.update((t, target, normal, .25)):
            raise RuntimeError("Invalid simulated observation")
        if i < 0:
            continue
        measured = i16_fk(q)
        model.check(q, measured)
        delta = measured[:3, 3] - target[:3, 3]
        error = np.linalg.norm(delta - HoverIntercept.GAP * normal)
        result = solver.solve(q, v, a, moving, t)
        velocity = (result.joints - q) / dt
        accel = (velocity - v) / dt
        jerk = (accel - a) / dt
        if (np.max(np.abs(velocity)) > .20 or np.max(np.abs(accel)) > .65 or
                np.max(np.abs(jerk)) > 11 or delta @ normal < HoverIntercept.FLOOR):
            raise RuntimeError("Simulated setpoint failed safety checks")
        rows.append([t, (target[0, 3] - start[0, 3]) * 1000, (measured[0, 3] - start[0, 3]) * 1000,
                     delta @ normal * 1000, error * 1000, result.milliseconds,
                     np.max(np.abs(accel)), np.max(np.abs(jerk))])
        q, v, a = result.joints, velocity, accel
    data = np.asarray(rows)
    return dict(samples=data.round(4).tolist(), p95_ms=round(float(np.percentile(data[:, 5], 95)), 2),
                rms_mm=round(float(np.mean(data[data[:, 0] >= 11., 4]**2)**.5), 2),
                peak_accel=round(float(data[:, 6].max()), 3), peak_jerk=round(float(data[:, 7].max()), 3))


if __name__ == "__main__":
    result = simulate()
    TRACE.parent.mkdir(parents=True, exist_ok=True)
    TRACE.write_text(json.dumps(result, allow_nan=False), encoding="utf8")
    print(TRACE, {k: v for k, v in result.items() if k != "samples"})

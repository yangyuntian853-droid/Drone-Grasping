"""Compare both hover modes on the same synthetic trajectory. No device I/O."""
import os
from pathlib import Path
import sys

os.environ.setdefault("OPENBLAS_NUM_THREADS", "1")
os.environ.setdefault("OMP_NUM_THREADS", "1")
import cv2
import numpy as np
import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT), str(ROOT / "tests")]
from test_adaptive_mpc import Immediate, commands
from test_hover_mpc import HOME, control, i16_fk, mpc_cell
from capture_sim.hover_mpc import rotation_delta


def compare(mode):
    with pytest.MonkeyPatch.context() as patch:
        cell = mpc_cell(patch)
        patch.setattr(control, "ThreadPoolExecutor", Immediate)
        home = i16_fk(HOME)
        axis = -home[:3, 2]
        events = []
        publish = control.PickSession.publish

        def sample(_):
            actual = i16_fk(cell.position)
            board = home.copy()
            u = 1. - np.cos(max(0., cell.now - 1.) * .94)
            board[:3, 3] += -.080*axis + .038*u*(home[:3, 0]+home[:3, 1])/np.sqrt(2)
            board[:3, :3] = cv2.Rodrigues(axis*np.deg2rad(12.*u))[0] @ home[:3, :3]
            return actual, (control.time()-.025, board, axis, .175)

        def record(session, phase, **data):
            if phase == "mpc_dual_follow":
                events.append(data)
            publish(session, phase, **data)

        cell.sample = sample
        patch.setattr(control.PickSession, "publish", record)
        state = cell.run(patch, mode=mode, cancel_at=8.)
        if state["phase"] != "stopped" or not events:
            raise RuntimeError(state)
        points = [home] + [i16_fk(np.array(args[0])) for _, args in commands(cell)]
        ticks = [(np.linalg.norm(a[:3, 3] - b[:3, 3])*1000/control.SERVO_TICK,
                  np.rad2deg(np.linalg.norm(rotation_delta(a, b)))/control.SERVO_TICK)
                 for a, b in zip(points, points[1:])]
        peak, turn = np.max(ticks, axis=0)
        rms = np.sqrt(np.mean([e["zone_error_mm"]**2 for e in events]))
        print(f"{mode}: {len(ticks)} simulated points, peak {peak:.2f} mm/s, "
              f"{turn:.2f} deg/s, outside-zone RMS {rms:.2f} mm")


if __name__ == "__main__":
    for profile in ("mpc_zone", "mpc_dynamic"):
        compare(profile)

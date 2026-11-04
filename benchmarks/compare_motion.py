"""Compare disturbed-motion forecasts and local compensation on the planar bench."""
import json
import sys
from pathlib import Path
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from capture_sim.config import Config
from capture_sim.simulation import Simulation


def main():
    rows = []
    output = ROOT / 'outputs/motion-compensation'
    output.mkdir(parents=True, exist_ok=True)
    for camera in ('fixed', 'd405_wrist'):
        for motion in ('free', 'driven', 'mixed', 'impulse'):
            for method, controller in (('ekf', 'window'), ('ekf', 'compensated'), ('adaptive', 'window'),
                                       ('adaptive', 'compensated')):
                for seed in (0, 7):
                    sim = Simulation(Config(method=method, controller=controller,
                        motion_profile=motion, camera_profile=camera, seed=seed, duration=8))
                    while not sim.done:
                        sim.step()
                    near = [r for r in sim.records if r['tracking_error_m'] < .08]
                    rows.append(dict(camera=camera, motion=motion, method=method,
                        controller=controller, seed=seed,
                        near_samples=len(near),
                        near_speed=float(np.mean([r['relative_speed_mps'] for r in near])) if near else None,
                        compensation_samples=sum(r['phase']=='COMPENSATE' for r in sim.records),
                        **sim.summary()))
                    (output / 'comparison.json').write_text(json.dumps(rows, indent=2))
                    print(camera, motion, method, controller, seed,
                          sim.capture_time, flush=True)


if __name__ == '__main__':
    main()

"""Reproduce pre/post closed-loop runs and fixed-input estimator replay.

Run from project root: .venv/bin/python benchmarks/compare_optimization.py
Legacy source is frozen from the collision-enabled version, before optimization.
"""
import argparse
import importlib.util
import json
from pathlib import Path
import sys
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from capture_sim.config import Config
from capture_sim.simulation import Simulation
from capture_sim.estimation import Estimator
from capture_sim.__main__ import save_run


def legacy(name):
    spec = importlib.util.spec_from_file_location('capture_sim._legacy_'+name,
        ROOT/'benchmarks'/'legacy'/f'{name}.py')
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def replay(source, cls):
    estimator = cls(source.c)
    j = 0
    errors = []
    # Same delivered measurements, forecast times AND ground truth for both
    # estimators, irrespective of their individual rejection decisions.
    for row in source.prediction_records:
        while j < len(source.observations) and source.observations[j]['t_delivery'] <= row['t_issued']+1e-9:
            obs = source.observations[j]
            estimator.update(obs['t_capture'], [obs['x_m'], obs['z_m']],
                             np.diag([obs['variance_x'], obs['variance_z']]))
            j += 1
        p = estimator.predict(row['t_target'])['p']
        errors.append(float(np.linalg.norm(p-[row['truth_x'], row['truth_z']])))
    return {'samples': len(errors), 'rmse_mm': float(np.sqrt(np.mean(np.square(errors)))*1000),
            'p95_mm': float(np.percentile(errors, 95)*1000)}


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--seeds', type=int, nargs='+', default=[0, 1, 2])
    parser.add_argument('--output', default='outputs/optimization/final')
    args = parser.parse_args()
    old_est = legacy('estimation').Estimator
    old_sim = legacy('simulation')
    old_sim.Estimator = old_est
    old_sim.World = legacy('world').World
    folder = ROOT/args.output
    folder.mkdir(parents=True, exist_ok=True)
    rows = []
    for amp, delay in [(25, 100), (50, 150)]:
        for seed in args.seeds:
            config = Config(amplitude_deg=amp, latency_ms=delay, seed=seed)
            before = old_sim.Simulation(config)
            after = Simulation(config)
            for label, sim in [('before', before), ('after', after)]:
                while not sim.done: sim.step()
                save_run(sim, folder/label/f'{amp}_{seed}')
            row = {'amplitude_deg': amp, 'seed': seed, 'before': before.summary(),
                   'after': after.summary(), 'replay_before': replay(before, old_est),
                   'replay_after': replay(before, Estimator)}
            rows.append(row)
            print(amp, seed, 'capture:', before.capture_time, '->', after.capture_time,
                  'replay RMSE:', row['replay_before']['rmse_mm'], '->', row['replay_after']['rmse_mm'], flush=True)
    (folder/'comparison.json').write_text(json.dumps(rows, indent=2))


if __name__ == '__main__':
    main()

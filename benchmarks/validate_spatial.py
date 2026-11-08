"""Reproducible RGB-D -> six-axis control -> simulated suction hold validation."""
import argparse
import hashlib
import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from capture_sim.config import Config
from capture_sim.simulation import Simulation


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--holdout', action='store_true', help='Run four additional seeds on three scenarios')
    args = parser.parse_args()
    scenarios = [(f"free_{amplitude}", {"amplitude_deg": amplitude, "duration": 8})
                 for amplitude in (5, 15, 25)]
    scenarios += [
        ("free_35", {"amplitude_deg": 35}),
        ("driven", {"motion_profile": "driven"}),
        ("mixed", {"motion_profile": "mixed"}),
        ("impulse", {"motion_profile": "impulse"}),
        ("vibration_3hz_1n", {"vibration_force": 1}),
        ("vibration_3hz_3n", {"vibration_force": 3}),
        ("vibration_6hz_1n", {"vibration_hz": 6, "vibration_force": 1}),
        ("initial_speed", {"initial_speed": .5}),
        ("degraded_vision", {"noise_mm": 5, "latency_ms": 150, "dropout": .1}),
        ("free_45_stress", {"amplitude_deg": 45}),
    ]
    seeds = (0, 7, 19)
    filename = 'results.json'
    if args.holdout:
        scenarios = [('free_25', {}), ('mixed', {'motion_profile': 'mixed'}),
                     ('vibration_3hz_3n', {'vibration_force': 3})]
        seeds = (3, 11, 23, 41)
        filename = 'holdout.json'
    output = ROOT / "outputs/spatial-repair"
    output.mkdir(parents=True, exist_ok=True)
    sources = ['capture_sim/spatial.py', 'capture_sim/aubo.py', 'capture_sim/vision.py',
               'capture_sim/config.py', 'capture_sim/models/aubo_i16.json']
    hashes = {name: hashlib.sha256((ROOT/name).read_bytes()).hexdigest() for name in sources}
    (output / 'source_hashes.json').write_text(json.dumps(hashes, indent=2))
    results = []
    for name, settings in scenarios:
        for seed in seeds:
            config = Config(workspace="spatial", camera_profile="d405_wrist",
                            controller="compensated", seed=seed, **settings)
            sim = Simulation(config)
            while not sim.done:
                sim.step()
            results.append(dict(scenario=name, **sim.summary()))
            (output / filename).write_text(json.dumps(results, indent=2))
            print(name, seed, "seal", sim.capture_time,
                  "hold", sim.summary()["hold_success"],
                  "losses", sim.seal_losses, flush=True)


if __name__ == "__main__":
    main()

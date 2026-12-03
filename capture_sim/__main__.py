import argparse
import csv
import json
from pathlib import Path
import time
from .config import Config, SPATIAL_VISION_MODES
from .simulation import Simulation


def save_run(sim, folder):
    folder.mkdir(parents=True, exist_ok=True)
    (folder/'summary.json').write_text(json.dumps(sim.summary(), indent=2, ensure_ascii=False))
    with (folder/'trajectory.csv').open('w') as f:
        writer = csv.DictWriter(f, fieldnames=sim.records[0].keys())
        writer.writeheader(); writer.writerows(sim.records)
    for name, rows in [('observations', sim.observations), ('predictions', sim.prediction_records)]:
        if rows:
            with (folder/f'{name}.csv').open('w') as f:
                writer = csv.DictWriter(f, fieldnames=rows[0].keys())
                writer.writeheader(); writer.writerows(rows)
    import cv2
    cv2.imwrite(str(folder/'camera.png'), sim.camera.last_image)


def benchmark(args):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    results = []
    root = Path(args.output)
    for seed in range(args.seeds):
        for method in ('reactive', 'cv', 'ekf'):
            sim = Simulation(Config(method=method, seed=seed, observation=args.observation, duration=args.duration,
                                    camera_profile=args.camera_profile, controller=args.controller, workspace=args.workspace, vibration_hz=args.vibration_hz, vibration_force=args.vibration_force, motion_profile=args.motion_profile, initial_speed=args.initial_speed))
            while not sim.done: sim.step()
            save_run(sim, root/f'{method}_{seed}')
            results.append(sim.summary())
            print(method, seed, 'forecast RMSE (mm):', sim.summary()['forecast_rmse_mm'], flush=True)
    (root/'comparison.json').write_text(json.dumps(results, indent=2))
    fig, axes = plt.subplots(1, 2, figsize=(10, 4), layout='constrained')
    colors = ['#93a3b8', '#e7ae4f', '#20ad99']
    for i, method in enumerate(('reactive', 'cv', 'ekf')):
        rows = [r for r in results if r['config']['method'] == method]
        vals = [r['forecast_rmse_mm'] for r in rows if r['forecast_rmse_mm'] is not None]
        if vals: axes[0].bar(method, sum(vals)/len(vals), color=colors[i])
        axes[1].bar(method, sum(r['capture_condition_met'] for r in rows)/len(rows), color=colors[i])
    axes[0].set(ylabel='Mean per-run forecast RMSE (mm)', title=f'{args.observation} observations | horizon 200 ms')
    axes[1].set(ylabel='Runs meeting contact conditions / all runs', ylim=(0, 1.1), title=f'Synthetic bench, {args.seeds} seeds')
    fig.savefig(root/'comparison.png', dpi=160)


def main():
    parser = argparse.ArgumentParser(description='Swinging payload capture lab')
    parser.add_argument('command', choices=['serve', 'run', 'benchmark', 'viewer', 'render'], nargs='?', default='serve')
    parser.add_argument('--method', choices=['reactive', 'cv', 'ekf', 'adaptive'], default='ekf')
    parser.add_argument('--observation', choices=['image', 'position'], default='image')
    parser.add_argument('--camera-profile', choices=['fixed', 'd405_wrist'], default='fixed')
    parser.add_argument('--controller', choices=['window', 'tracking', 'compensated'], default='window')
    parser.add_argument('--duration', type=float, default=12.)
    parser.add_argument('--seeds', type=int, default=3)
    parser.add_argument('--port', type=int, default=8765)
    parser.add_argument('--open-browser', action='store_true')
    parser.add_argument('--output', default='outputs/demo')
    parser.add_argument('--motion-profile', choices=['free', 'driven', 'mixed', 'impulse'], default='free')
    parser.add_argument('--initial-speed', type=float, default=0.)
    parser.add_argument('--workspace', choices=['planar','spatial'], default='planar')
    parser.add_argument('--spatial-vision', choices=SPATIAL_VISION_MODES, default=Config.spatial_vision,
                        help='Spatial pose observations: prefer tags with depth fallback, tags only, or depth only')
    parser.add_argument('--vibration-hz', type=float, default=3.)
    parser.add_argument('--vibration-force', type=float, default=0.)
    args = parser.parse_args()
    if args.command == 'serve':
        from .server import serve
        serve(args.port, args.open_browser, Config(workspace=args.workspace, vibration_hz=args.vibration_hz, vibration_force=args.vibration_force, camera_profile=args.camera_profile,
              controller=args.controller, motion_profile=args.motion_profile, initial_speed=args.initial_speed, method=args.method, observation=args.observation,
              duration=args.duration, spatial_vision=args.spatial_vision)); return
    if args.command == 'benchmark' and args.workspace == 'spatial':
        parser.error('Spatial mode uses its dedicated XYZ estimator; use run or spatial tests for validation')
    if args.command == 'benchmark':
        if not 1 <= args.seeds <= 100: parser.error('--seeds must be 1..100')
        benchmark(args); return
    sim = Simulation(Config(method=args.method, observation=args.observation, duration=args.duration,
                            camera_profile=args.camera_profile, controller=args.controller, workspace=args.workspace,
                            vibration_hz=args.vibration_hz, vibration_force=args.vibration_force, motion_profile=args.motion_profile,
                            initial_speed=args.initial_speed, spatial_vision=args.spatial_vision))
    if args.command == 'viewer':
        import mujoco.viewer
        with mujoco.viewer.launch_passive(sim.world.model, sim.world.data) as viewer:
            viewer.cam.lookat[:] = [-.15, 0, 1]
            viewer.cam.distance = 2.8; viewer.cam.azimuth = 120; viewer.cam.elevation = -20
            while viewer.is_running() and not sim.done:
                start = time.monotonic()
                with viewer.lock(): sim.advance(1/30)
                viewer.sync(); time.sleep(max(0, 1/30-(time.monotonic()-start)))
    else:
        while not sim.done: sim.step()
    folder = Path(args.output)
    save_run(sim, folder)
    if args.command == 'render':
        import mujoco
        import cv2
        with mujoco.Renderer(sim.world.model, height=720, width=960) as renderer:
            renderer.update_scene(sim.world.data, camera='overview')
            rgb = renderer.render()
            cv2.imwrite(str(folder/'scene.png'), cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR))
    print(json.dumps(sim.summary(), indent=2, ensure_ascii=False))


if __name__ == '__main__':
    main()

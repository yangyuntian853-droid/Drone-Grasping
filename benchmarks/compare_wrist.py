"""D405-inspired wrist-camera ablation; never an AUBO-i16 performance claim."""
import argparse
import json
import sys
import statistics
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT))
from capture_sim.config import Config
from capture_sim.simulation import Simulation
from capture_sim.__main__ import save_run


def aggregate(rows):
    result=[]
    for variant in dict.fromkeys(row['variant'] for row in rows):
        for amplitude in sorted({row['amplitude'] for row in rows}):
            group=[r for r in rows if r['variant']==variant and r['amplitude']==amplitude]
            if not group: continue
            times=[r['first_capture_time_s'] for r in group if r['capture_condition_met']]
            result.append(dict(variant=variant, amplitude=amplitude, runs=len(group), successes=len(times),
                mean_detection_percent=round(statistics.mean(r['detection_rate']*100 for r in group),2),
                mean_capture_time_success_only=round(statistics.mean(times),3) if times else None,
                max_penetration_mm=max(r['max_penetration_mm'] for r in group)))
    return result


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--seeds',type=int,nargs='+',default=[0,1,2,7,19])
    parser.add_argument('--output',default='outputs/wrist-optimization/final')
    args=parser.parse_args()
    root=Path(args.output);root.mkdir(parents=True,exist_ok=True)
    rows=[]
    variants={'compact_window':dict(camera_lateral_offset=-.10,controller='window'),
              'wide_window':dict(camera_lateral_offset=-.27,controller='window'),
              'wide_tracking':dict(camera_lateral_offset=-.27,controller='tracking')}
    for amplitude,latency in [(25,100),(50,150)]:
        for seed in args.seeds:
            for name,options in variants.items():
                sim=Simulation(Config(camera_profile='d405_wrist',amplitude_deg=amplitude,
                                      latency_ms=latency,seed=seed,**options))
                while not sim.done:sim.step()
                save_run(sim,root/name/f'{amplitude}_{seed}')
                row={'variant':name,'amplitude':amplitude,'seed':seed,**sim.summary()}
                rows.append(row)
                (root/'comparison.json').write_text(json.dumps(rows,indent=2,ensure_ascii=False))
                print(name,amplitude,seed,'capture',sim.capture_time,'detection',round(row['detection_rate'],3),
                      'penetration_mm',round(row['max_penetration_mm'],4),flush=True)
    (root/'aggregate.json').write_text(json.dumps(aggregate(rows),indent=2))


if __name__=='__main__':main()

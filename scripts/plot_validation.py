#!/usr/bin/env python3
"""Generate release figures from existing derived CSV and JSON evidence only."""
import argparse
import csv
import json
import math
from pathlib import Path


def load_csv(path, required):
    with path.open(newline='') as f:
        reader = csv.DictReader(f)
        if not set(required).issubset(reader.fieldnames or []):
            raise ValueError(f'Unexpected schema: {path}')
        rows = list(reader)
    if not rows:
        raise ValueError(f'Empty CSV: {path}')
    return rows


def nums(rows, key):
    values = [float(r[key]) for r in rows]
    if not all(math.isfinite(v) for v in values):
        raise ValueError(f'Nonfinite values: {key}')
    return values


def elapsed(rows, key, scale=1e9):
    # Subtract integer nanosecond stamps before conversion.
    raw = [int(r[key]) if scale == 1e9 else float(r[key]) for r in rows]
    return [(v - raw[0])/scale for v in raw]


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--root', type=Path, default=Path('docs/validation'))
    a = p.parse_args(); root = a.root
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    out = root/'figures'; out.mkdir(parents=True, exist_ok=True)

    def save(name):
        plt.tight_layout(); plt.savefig(out/name, dpi=180, bbox_inches='tight'); plt.close()
        print(out/name)

    # Source: raw derived scored forecast rows, not a hardcoded curve.
    f = root/'pedestrian_prediction/prediction_live_20261210_205707/scored_predictions.csv'
    rows = load_csv(f, ['horizon_s','cv_error_m','stationary_error_m'])
    hs = sorted(set(nums(rows,'horizon_s')))
    plt.figure(figsize=(7,4))
    for key,label in [('cv_error_m','Constant velocity'),('stationary_error_m','Stationary baseline')]:
        means = []
        for h in hs:
            vals = nums([r for r in rows if float(r['horizon_s']) == h],key)
            means.append(sum(vals)/len(vals))
        plt.plot(hs, means, marker='o',label=label)
    plt.xlabel('Forecast horizon (s)'); plt.ylabel('Mean position error (m)'); plt.title('Pedestrian forecast error — one live capture'); plt.grid(alpha=.25); plt.legend(); save('prediction_error.png')

    plt.figure(figsize=(8,4))
    for mode in ('shadow','active'):
        rows = load_csv(root/f'predictive_benchmark/{mode}/paired_world_poses.csv',['sim_ns','center_separation_m'])
        plt.plot(elapsed(rows,'sim_ns'),nums(rows,'center_separation_m'),label=mode)
    plt.axhline(.8,linestyle='--',label='Experimental threshold'); plt.xlabel('Elapsed simulation time from first paired mission pose (s)'); plt.ylabel('Center separation (m)'); plt.title('Predictive governor — one pair, no separation improvement'); plt.grid(alpha=.25); plt.legend(); save('predictive_comparison.png')

    rows=load_csv(root/'static_obstacle/robot_clearance.csv',['sim_ns','nominal_clearance_m'])
    plt.figure(figsize=(7,4)); plt.plot(elapsed(rows,'sim_ns'),nums(rows,'nominal_clearance_m')); plt.axhline(0,linestyle='--'); plt.xlabel('Elapsed simulation time (s)'); plt.ylabel('Nominal clearance (m)'); plt.title('Unmapped crate — sampled footprint-proxy clearance'); plt.grid(alpha=.25); save('static_obstacle_clearance.png')

    folder=root/'watchdog_sim_motion'; m=json.loads((folder/'metrics.json').read_text())
    if m.get('passed') is not True: raise ValueError('Saved watchdog experiment did not pass')
    cut=float(m['last_publish'][0]); plt.figure(figsize=(7,4))
    for name,label in [('output','Safety output'),('odom','Odometry')]:
        rows=load_csv(folder/f'{name}.csv',['wall_s','v'])
        selected=[r for r in rows if cut-1.5<=float(r['wall_s'])<=cut+2.5]
        if not selected: raise ValueError(f'No watchdog data: {name}')
        plt.plot([float(r['wall_s'])-cut for r in selected],nums(selected,'v'),label=label)
    plt.axvline(0,linestyle='--',label='Last raw publication'); plt.xlabel('Local wall time relative to last publication (s)'); plt.ylabel('Linear velocity (m/s)'); plt.title('Simulated watchdog — recorded velocity response'); plt.grid(alpha=.25); plt.legend(); save('watchdog_motion.png')

    rows=load_csv(root/'lidar_tracking/evaluation.csv',['scan_sim_ns','truth_x_lidar_m','estimate_x_m','error_m'])
    t=elapsed(rows,'scan_sim_ns'); valid=[(x,float(r['estimate_x_m']),float(r['error_m'])) for x,r in zip(t,rows) if r['estimate_x_m'] and r['error_m']]
    if not valid or not all(math.isfinite(v) for row in valid for v in row): raise ValueError('Missing or nonfinite LiDAR estimates')
    plt.figure(figsize=(8,4)); plt.plot(t,nums(rows,'truth_x_lidar_m'),label='Actor root in LiDAR frame'); plt.scatter([r[0] for r in valid],[r[1] for r in valid],s=7,label='LiDAR estimate'); plt.xlabel('Elapsed simulation time (s)'); plt.ylabel('LiDAR-frame x (m)'); plt.title('Stationary single-actor LiDAR tracking'); plt.grid(alpha=.25); plt.legend(); save('lidar_tracking.png')
    plt.figure(figsize=(7,4)); plt.scatter([r[0] for r in valid],[r[2] for r in valid],s=7); plt.axhline(.5,linestyle='--',label='Evaluation tolerance'); plt.xlabel('Elapsed simulation time (s)'); plt.ylabel('Centroid-to-root error (m)'); plt.title('LiDAR tracking error — matched estimates only'); plt.grid(alpha=.25); plt.legend(); save('lidar_error.png')

if __name__ == '__main__': main()

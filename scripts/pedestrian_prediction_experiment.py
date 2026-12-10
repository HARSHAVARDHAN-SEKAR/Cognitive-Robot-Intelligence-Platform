#!/usr/bin/env python3
"""Simulation-only named actor prediction; no navigation or safety outputs.

Uses a 0.5 s historical secant velocity and 6 future steps of 0.5 s.
Scores causal forecasts against later samples with bounded interpolation.
"""
import argparse
import bisect
import csv
import json
import math
from pathlib import Path
import time

NS = 1_000_000_000
STEP = NS // 2
MAX_GAP = NS // 4
HORIZON = 6
FIELDS = ['sim_sample_ns', 'frame', 'entity', 'x_m', 'y_m', 'z_m']


def interpolate(rows, t):
    """Rows are sorted (integer ns, x, y); never extrapolate."""
    i = bisect.bisect_left(rows, (t, -math.inf, -math.inf))
    if i < len(rows) and rows[i][0] == t:
        return rows[i][1:]
    if i == 0 or i == len(rows):
        return None
    a, b = rows[i-1], rows[i]
    if b[0] - a[0] > MAX_GAP:
        return None
    u = (t-a[0])/(b[0]-a[0])
    return tuple(a[j]+u*(b[j]-a[j]) for j in (1, 2))


class Predictor:
    def __init__(self):
        self.history = []
        self.forecasts = []
        self.last_origin = None

    def add(self, t, x, y):
        if not all(map(math.isfinite, (x, y))) or t < 0:
            raise ValueError('Invalid actor sample')
        if self.history and t <= self.history[-1][0]:
            raise ValueError('Non-increasing actor time; start a fresh experiment')
        self.history.append((t, x, y))
        if self.last_origin is not None and t-self.last_origin < STEP:
            return None
        past = interpolate(self.history, t-STEP)
        if past is None:
            return None
        vx, vy = (x-past[0])/0.5, (y-past[1])/0.5
        f = (t, x, y, vx, vy)
        self.forecasts.append(f)
        self.last_origin = t
        return f


def future(f, k):
    t, x, y, vx, vy = f
    return t+k*STEP, x+vx*k*0.5, y+vy*k*0.5


def save_csv(path, fields, rows):
    with path.open('w', newline='') as h:
        w = csv.writer(h)
        w.writerow(fields)
        w.writerows(rows)


def evaluate(p, out):
    all_rows = []
    cv, stationary = [], []
    for f in p.forecasts:
        t, x, y, vx, vy = f
        block = []
        for k in range(1, HORIZON+1):
            target, px, py = future(f, k)
            truth = interpolate(p.history, target)
            if truth is None:
                break
            gx, gy = truth
            block.append((t, target, k*0.5, px, py, gx, gy,
                          math.hypot(px-gx, py-gy), math.hypot(x-gx, y-gy)))
        # Same complete horizons and evaluation samples for both methods.
        if len(block) == HORIZON:
            all_rows.extend(block)
            cv.append([r[-2] for r in block])
            stationary.append([r[-1] for r in block])
    def scores(errors):
        if not errors:
            return None
        means = [sum(e[k] for e in errors)/len(errors) for k in range(HORIZON)]
        return {'ADE_m': sum(means)/HORIZON, 'FDE_m': means[-1],
                'mean_error_by_horizon_m': {str((k+1)*0.5): v for k,v in enumerate(means)}}
    save_csv(out/'forecasts.csv', ['origin_ns','origin_x_m','origin_y_m','vx_mps','vy_mps'], p.forecasts)
    save_csv(out/'scored_predictions.csv', ['origin_ns','target_ns','horizon_s','pred_x_m','pred_y_m','observed_x_m','observed_y_m','cv_error_m','stationary_error_m'], all_rows)
    report = {'source': 'Gazebo actor ground truth; world frame',
              'actor_samples': len(p.history),
              'simulation_span_s': (p.history[-1][0]-p.history[0][0])/NS if len(p.history)>1 else 0,
              'forecast_origins': len(p.forecasts), 'complete_scored_origins': len(cv),
              'unscored_origins': len(p.forecasts)-len(cv), 'horizon_s': 3.0,
              'velocity_window_s': 0.5, 'forecast_step_s': 0.5,
              'max_interpolation_gap_s': MAX_GAP/NS,
              'constant_velocity': scores(cv), 'stationary_baseline': scores(stationary),
              'evaluation_available': bool(cv),
              'limitations': ['Simulator ground truth, not sensor tracking', 'Rendering latency not measured', 'Overlapping forecasts from a single scripted route are not independent trials', 'No command, safety or Nav2 integration']}
    (out/'metrics.json').write_text(json.dumps(report, indent=2)+'\n')
    print(json.dumps(report, indent=2))
    return bool(cv)


def offline(a, p):
    with a.actor_csv.open(newline='') as h:
        for r in csv.DictReader(h):
            if r['entity'] == a.actor:
                if r['frame'] != 'world':
                    raise ValueError('Expected world-frame actor data')
                p.add(int(r['sim_sample_ns']), float(r['x_m']), float(r['y_m']))


def live(a, p):
    import rclpy
    from geometry_msgs.msg import PoseStamped
    from nav_msgs.msg import Path as RosPath
    from tf2_msgs.msg import TFMessage
    from builtin_interfaces.msg import Time
    rclpy.init()
    node = rclpy.create_node('crip_pedestrian_prediction_experiment')
    pub = node.create_publisher(RosPath, '/experiment/pedestrian_prediction/path', 10)
    actors, robots = [], []
    def stamp(t):
        return Time(sec=int(t//NS), nanosec=int(t%NS))
    def ns(t):
        return t.sec*NS+t.nanosec
    def actor_cb(msg):
        for tr in msg.transforms:
            if tr.child_frame_id != a.actor:
                continue
            if tr.header.frame_id != 'world':
                raise ValueError('Unexpected actor frame')
            t = ns(tr.header.stamp)
            q = tr.transform.translation
            f = p.add(t, q.x, q.y)
            actors.append((t,'world',a.actor,q.x,q.y,q.z))
            if f is None:
                continue
            path = RosPath()
            path.header.frame_id = 'world'
            path.header.stamp = stamp(t)
            for k in range(HORIZON+1):
                target, x, y = future(f,k)
                pose = PoseStamped()
                pose.header.frame_id = 'world'
                pose.header.stamp = stamp(target)
                pose.pose.position.x = x
                pose.pose.position.y = y
                pose.pose.orientation.w = 1.0
                path.poses.append(pose)
            pub.publish(path)
    def robot_cb(msg):
        q = msg.pose.position
        if msg.header.frame_id == 'world':
            robots.append((ns(msg.header.stamp),'world','crip_robot',q.x,q.y,q.z))
    node.create_subscription(TFMessage, '/ground_truth/pedestrians', actor_cb, 10)
    node.create_subscription(PoseStamped, '/ground_truth/robot', robot_cb, 10)
    deadline = time.monotonic()+a.seconds
    try:
        while rclpy.ok() and time.monotonic()<deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
    finally:
        save_csv(a.out/'actor.csv',FIELDS,actors)
        save_csv(a.out/'robot.csv',FIELDS,robots)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


def self_test():
    import tempfile
    with tempfile.TemporaryDirectory() as d:
        p = Predictor()
        for i in range(101):
            t = i*100_000_000
            p.add(t, 0.8*t/NS, -0.2*t/NS)
        assert evaluate(p, Path(d))
        m = json.loads((Path(d)/'metrics.json').read_text())
        assert m['constant_velocity']['ADE_m'] < 1e-10
        assert m['stationary_baseline']['FDE_m'] > 2.4
        assert interpolate([(0,0.,0.),(NS,1.,1.)],NS//2) is None
        try:
            p.add(0,0.,0.)
        except ValueError:
            pass
        else:
            raise AssertionError('Clock reset not rejected')
    print('PASS: synthetic constant-velocity, gap and timestamp tests (not Gazebo results)')


def main():
    a = argparse.ArgumentParser(description=__doc__)
    a.add_argument('--actor-csv', type=Path, help='Offline mode; existing actor.csv')
    a.add_argument('--seconds',type=float,default=45.,help='Wall-time live capture duration')
    a.add_argument('--out',type=Path)
    a.add_argument('--actor',default='campus_pedestrian')
    a.add_argument('--self-test',action='store_true')
    args = a.parse_args()
    if args.self_test:
        self_test()
        return 0
    if args.out is None or args.seconds <= 0:
        a.error('--out and positive --seconds required')
    args.out.mkdir(parents=True,exist_ok=False)
    p = Predictor()
    if args.actor_csv:
        offline(args,p)
    else:
        live(args,p)
    return 0 if evaluate(p,args.out) else 1

if __name__ == '__main__':
    raise SystemExit(main())

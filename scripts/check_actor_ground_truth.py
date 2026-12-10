#!/usr/bin/env python3
"""Bounded runtime smoke test; saves observed poses, never fabricates samples."""
import argparse
import csv
import json
import math
from pathlib import Path
import time
import rclpy
from tf2_msgs.msg import TFMessage
from geometry_msgs.msg import PoseStamped


def main():
    p = argparse.ArgumentParser()
    p.add_argument('--seconds', type=float, default=20.0)
    p.add_argument('--out', type=Path, required=True)
    p.add_argument('--actor', default='campus_pedestrian')
    a = p.parse_args()
    a.out.mkdir(parents=True, exist_ok=True)
    rclpy.init()
    node = rclpy.create_node('check_actor_ground_truth')
    actor, robot = [], []
    names = set()

    def ts(stamp):
        return stamp.sec * 1_000_000_000 + stamp.nanosec

    def actor_cb(msg):
        for t in msg.transforms:
            names.add(t.child_frame_id)
            if t.child_frame_id == a.actor:
                q = t.transform.translation
                actor.append((ts(t.header.stamp), t.header.frame_id, t.child_frame_id, q.x, q.y, q.z))

    def robot_cb(msg):
        q = msg.pose.position
        robot.append((ts(msg.header.stamp), msg.header.frame_id, 'crip_robot', q.x, q.y, q.z))

    node.create_subscription(TFMessage, '/ground_truth/pedestrians', actor_cb, 10)
    node.create_subscription(PoseStamped, '/ground_truth/robot', robot_cb, 10)
    deadline = time.monotonic() + a.seconds
    try:
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
    finally:
        node.destroy_node()
        rclpy.shutdown()
    for name, rows in [('actor', actor), ('robot', robot)]:
        with (a.out / (name + '.csv')).open('w', newline='') as f:
            w = csv.writer(f)
            w.writerow(['sim_sample_ns', 'frame', 'entity', 'x_m', 'y_m', 'z_m'])
            w.writerows(rows)
    finite = all(math.isfinite(v) for row in actor + robot for v in row[3:])
    monotonic = all(b[0] > x[0] for x, b in zip(actor, actor[1:]))
    span = (actor[-1][0] - actor[0][0]) / 1e9 if len(actor) > 1 else 0.0
    excursion = max((math.hypot(r[3]-actor[0][3], r[4]-actor[0][4]) for r in actor), default=0.0)
    report = dict(actor_names=sorted(names), actor_samples=len(actor), robot_samples=len(robot),
                  sim_span_s=span, actor_max_displacement_from_first_m=excursion,
                  actor_sim_sample_rate_hz=(len(actor)-1)/span if span > 0 else None,
                  finite=finite, strictly_increasing_actor_stamps=monotonic,
                  frame_ids=sorted({r[1] for r in actor+robot}),
                  limitations=['ECM sample timestamp; rendering update latency is not measured',
                               'Simulator ground truth only; not sensor-based tracking',
                               'No physical collision or minimum clearance claim'])
    report['passed'] = bool(len(actor)>=20 and len(robot)>=20 and finite and monotonic and
                            span>=2 and excursion>=0.5 and report['frame_ids']==['world'])
    (a.out/'report.json').write_text(json.dumps(report, indent=2)+'\n')
    print(json.dumps(report, indent=2))
    return 0 if report['passed'] else 1

if __name__ == '__main__':
    raise SystemExit(main())

#!/usr/bin/env python3
"""Isolated ROS 2 integration test of the installed CRIP safety supervisor.
No connection to robot command topics. Synthetic sensors, wall-clock timers.
"""
import argparse
import json
import math
import os
import time
from pathlib import Path

PREFIX = '/watchdog_test'
TIMEOUT = 0.5
EPS = 1e-6


def moving(row):
    return max(abs(v) for v in row[1:]) > EPS


def score(rows, audits, cut, end):
    before = [r for r in rows if cut - 0.3 <= r[0] <= cut]
    after = [r for r in rows if cut < r[0] <= end]
    zeros = [r[0] for r in after if not moving(r)]
    settled = [r for r in after if r[0] >= cut + 0.8]
    timeout_audits = [t for t, s in audits if cut < t <= end and 'watchdog stop (no command)' in s.lower()]
    delay = zeros[0] - cut if zeros else None
    passed = (any(moving(r) for r in before) and delay is not None
              and 0.35 <= delay <= 0.8 and len(settled) >= 10
              and not any(moving(r) for r in settled) and bool(timeout_audits))
    return {'moving_samples_before_cut': sum(moving(r) for r in before),
            'first_zero_receipt_after_last_publish_s': delay,
            'settled_output_samples': len(settled),
            'settled_nonzero_samples': sum(moving(r) for r in settled),
            'watchdog_audit_samples': len(timeout_audits), 'passed': passed}


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--out', default='/recordings/watchdog_runtime_v1')
    ap.add_argument('--self-test', action='store_true')
    args = ap.parse_args()
    if args.self_test:
        good = [(0.8, .1, 0), (1.0, .1, 0)] + [(1.5+i*.05, 0, 0) for i in range(31)]
        assert score(good, [(1.51, 'watchdog stop (no command)')], 1, 3)['passed']
        assert not score(good+[(2.0,.1,0)], [(1.51, 'watchdog stop (no command)')], 1, 3)['passed']
        assert not score(good, [], 1, 3)['passed']
        print('PASS: synthetic watchdog scoring tests (not ROS runtime evidence)')
        return 0
    if os.environ.get('ROS_DOMAIN_ID') != '77':
        raise SystemExit('Refusing to run: set ROS_DOMAIN_ID=77 for isolation')
    import rclpy
    from rclpy.node import Node
    from rclpy.executors import SingleThreadedExecutor
    from geometry_msgs.msg import Twist
    from sensor_msgs.msg import LaserScan
    from nav_msgs.msg import Odometry
    from std_msgs.msg import String
    from crip_safety.supervisor_node import SupervisorNode
    import csv

    topics = ['/cmd_vel_raw', '/cmd_vel', '/scan', '/odom', '/safety/estop', '/safety/audit', '/confidence/report']
    rosargs = ['watchdog_test', '--ros-args', '-r', '__ns:='+PREFIX,
               '-p', 'use_sim_time:=false', '-p', 'cmd_timeout:=0.5', '-p', 'rate:=20.0']
    for topic in topics:
        rosargs.extend(['-r', topic+':='+PREFIX+topic])
    rclpy.init(args=rosargs)
    supervisor = SupervisorNode()
    probe = Node('watchdog_probe', use_global_arguments=False)
    executor = SingleThreadedExecutor()
    executor.add_node(supervisor)
    executor.add_node(probe)
    rows, audits, input_times, phases = [], [], [], []
    start = time.monotonic()
    now = lambda: time.monotonic()-start
    results = []
    try:
        if supervisor.cmd_pub.topic_name != PREFIX+'/cmd_vel':
            raise RuntimeError('Output remapping not verified; refusing to publish input')
        raw = probe.create_publisher(Twist, PREFIX+'/cmd_vel_raw', 10)
        scan = probe.create_publisher(LaserScan, PREFIX+'/scan', 10)
        odom = probe.create_publisher(Odometry, PREFIX+'/odom', 10)
        probe.create_subscription(Twist, PREFIX+'/cmd_vel', lambda m: rows.append((now(),m.linear.x,m.angular.z)), 10)
        probe.create_subscription(String, PREFIX+'/safety/audit', lambda m: audits.append((now(),m.data)), 10)
        sensor_next = 0.0
        def sensors():
            nonlocal sensor_next
            if now() >= sensor_next:
                s = LaserScan(); s.angle_min=-math.pi; s.angle_increment=2*math.pi/360
                s.angle_max=s.angle_min+359*s.angle_increment; s.range_min=.12; s.range_max=12.; s.ranges=[5.]*360
                s.header.stamp=probe.get_clock().now().to_msg(); s.header.frame_id='test_lidar'
                scan.publish(s)
                o=Odometry(); o.header.stamp=s.header.stamp; o.pose.pose.orientation.w=1.; odom.publish(o)
                sensor_next=now()+.05
        def run(seconds, drive=False):
            end=now()+seconds; next_raw=0.
            while now()<end and rclpy.ok():
                sensors()
                if drive and now()>=next_raw:
                    m=Twist(); m.linear.x=.1; m.angular.z=.15
                    raw.publish(m); input_times.append(now()); next_raw=now()+.1
                executor.spin_once(timeout_sec=.01)
        run(2.)
        startup=[r for r in rows if r[0]>=1.]
        startup_pass=len(startup)>=10 and not any(moving(r) for r in startup)
        for trial in range(1,4):
            run(2., True)
            if not input_times: raise RuntimeError('No input commands published')
            cut=input_times[-1]
            run(2.)
            end=now(); phases.append((trial,cut,end))
            results.append({'trial':trial, **score(rows,audits,cut,end)})
        report={'test':'isolated installed ROS 2 supervisor; synthetic clear scan and origin odometry',
                'clock':'wall time; monotonic local publish/receipt observations', 'ros_domain_id':77,
                'output_topic':supervisor.cmd_pub.topic_name, 'configured_timeout_s':float(supervisor.get_parameter('cmd_timeout').value),
                'startup_zero_check_passed':startup_pass, 'trials':results,
                'passed':startup_pass and len(results)==3 and all(r['passed'] for r in results),
                'limitations':['No robot or actuator motion tested','Synthetic sensor inputs; no simulation-time pause or clock-jump test','Timing is last test publication to first local zero receipt, not exact supervisor input timeout or hardware latency']}
        out=Path(args.out); out.mkdir(parents=True,exist_ok=False)
        for name, header, data in [('commands.csv',['elapsed_s','linear_x','angular_z'],rows),('audit.csv',['elapsed_s','audit'],audits),('input.csv',['elapsed_s'],[(t,) for t in input_times]),('phases.csv',['trial','last_input_s','end_s'],phases)]:
            with (out/name).open('w',newline='') as f:
                w=csv.writer(f); w.writerow(header); w.writerows(data)
        (out/'metrics.json').write_text(json.dumps(report,indent=2)+'\n')
        print(json.dumps(report,indent=2))
        return 0 if report['passed'] else 1
    finally:
        executor.shutdown(); probe.destroy_node(); supervisor.destroy_node(); rclpy.shutdown()

if __name__=='__main__':
    raise SystemExit(main())

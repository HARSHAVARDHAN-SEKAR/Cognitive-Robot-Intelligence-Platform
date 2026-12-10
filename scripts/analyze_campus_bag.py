#!/usr/bin/env python3
"""Read an existing CRIP MCAP bag offline; never publish to the ROS graph."""
import argparse
import csv
import json
import math
from collections import Counter, defaultdict
from pathlib import Path


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('bag')
    p.add_argument('--out', required=True)
    a = p.parse_args()
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message
    out = Path(a.out)
    out.mkdir(parents=True, exist_ok=True)
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=a.bag, storage_id='mcap'),
                rosbag2_py.ConverterOptions('', ''))
    wanted = {'/brain/explanation', '/brain/goal_pose', '/odom', '/amcl_pose',
              '/cmd_vel', '/cmd_vel_nav', '/cmd_vel_raw', '/perception/front_range',
              '/safety/audit', '/safety/estop', '/dynamic_pose/info', '/prediction/summary',
              '/vlm/assessment', '/plan', '/local_plan'}
    types = {x.name: x.type for x in reader.get_all_topics_and_types()}
    selected = sorted(wanted.intersection(types))
    reader.set_filter(rosbag2_py.StorageFilter(topics=selected))
    classes = {k: get_message(types[k]) for k in selected}
    rows = defaultdict(list)
    names = Counter()
    counts = Counter()
    odom_frames = set()
    while reader.has_next():
        topic, data, t = reader.read_next()
        msg = deserialize_message(data, classes[topic])
        counts[topic] += 1
        if topic == '/dynamic_pose/info':
            for tr in msg.transforms:
                names[tr.child_frame_id or '(empty)'] += 1
            continue
        if topic == '/odom':
            pos = msg.pose.pose.position
            odom_frames.add(msg.header.frame_id)
            rows['odom'].append((t, pos.x, pos.y, msg.twist.twist.linear.x, msg.twist.twist.angular.z))
        elif topic == '/amcl_pose':
            pos = msg.pose.pose.position
            rows['amcl'].append((t, pos.x, pos.y, msg.header.frame_id))
        elif topic == '/brain/goal_pose':
            rows['goal'].append((t, msg.pose.position.x, msg.pose.position.y, msg.header.frame_id))
        elif topic.startswith('/cmd_vel'):
            rows[topic[1:]].append((t, msg.linear.x, msg.angular.z))
        elif topic == '/perception/front_range':
            rows['front_range'].append((t, float(msg.data)))
        elif topic in ('/brain/explanation', '/safety/audit', '/safety/estop', '/prediction/summary'):
            rows[topic.split('/')[-1]].append((t, msg.data))
        elif topic in ('/plan', '/local_plan'):
            pts = [s.pose.position for s in msg.poses]
            length = sum(math.hypot(b.x-a.x, b.y-a.y) for a,b in zip(pts, pts[1:]))
            rows[topic[1:]].append((t, len(pts), length, msg.header.frame_id))
    # Use recorder receipt timestamps throughout, not a mixture of simulation and wall clocks.
    starts = [t for t,s in rows['explanation'] if 'navigating to ' in s.lower()]
    ends = [t for t,s in rows['explanation'] if 'mission finished:' in s.lower()]
    if len(starts) != 1 or len(ends) != 1 or ends[0] <= starts[0]:
        raise SystemExit('Expected exactly one complete mission in bag; inspect /brain/explanation first.')
    start, end = starts[0], ends[0]
    def window(key):
        return [r for r in rows[key] if start <= r[0] <= end]
    def dump(key, headers):
        with (out / (key+'.csv')).open('w', newline='') as f:
            w = csv.writer(f)
            w.writerow(['receipt_time_ns', 'relative_wall_time_s', *headers])
            for t,*values in rows[key]:
                w.writerow([t, (t-start)/1e9, *values])
    schemas = {'odom':['x_m','y_m','linear_mps','angular_radps'],
               'amcl':['x_m','y_m','frame'], 'goal':['x_m','y_m','frame'],
               'front_range':['range_m'], 'explanation':['text'], 'audit':['text'],
               'estop':['active'], 'summary':['text'], 'plan':['poses','path_length_m','frame'],
               'local_plan':['poses','path_length_m','frame']}
    for key in ('cmd_vel','cmd_vel_nav','cmd_vel_raw'):
        schemas[key] = ['linear_mps','angular_radps']
    for key, headers in schemas.items():
        dump(key,headers)
    odom = window('odom')
    dist = sum(math.hypot(b[1]-a[1],b[2]-a[2]) for a,b in zip(odom,odom[1:])) if len(odom)>1 else None
    ranges = [r[1] for r in window('front_range') if math.isfinite(r[1]) and r[1]>0]
    cmd = window('cmd_vel')
    goals = window('goal') or rows['goal']
    amcl = window('amcl')
    error = None
    if goals and amcl and goals[-1][3] == amcl[-1][3] == 'map':
        error = math.hypot(amcl[-1][1]-goals[-1][1],amcl[-1][2]-goals[-1][2])
    metrics = {'bag':a.bag, 'mission_receipt_duration_s':(end-start)/1e9,
               'mission_end_event':next(s for t,s in rows['explanation'] if t==end),
               'odom_frames':sorted(odom_frames),'odom_samples_in_mission':len(odom),
               'odom_sample_span_s':(odom[-1][0]-odom[0][0])/1e9 if len(odom)>1 else None,
               'odom_sampled_path_length_m':dist,
               'max_abs_odom_linear_mps':max((abs(r[3]) for r in odom),default=None),
               'max_abs_command_linear_mps':max((abs(r[1]) for r in cmd),default=None),
               'minimum_reported_front_range_m':min(ranges,default=None),
               'last_in_mission_amcl_to_goal_distance_m':error,
               'last_in_mission_amcl_age_at_result_s':(end-amcl[-1][0])/1e9 if amcl else None,
               'decoded_topic_counts':dict(counts), 'dynamic_child_frame_counts':dict(names),
               'limitations':['Receipt times are not simulation timestamps.',
                              'Odometry path length is an estimate, not independent ground truth.',
                              'Front range is not identified pedestrian clearance.',
                              'Last AMCL sample may precede the actual final pose.',
                              'No inference of physical collision avoidance or human recognition.']}
    (out/'metrics.json').write_text(json.dumps(metrics,indent=2,allow_nan=False)+'\n')
    print(json.dumps(metrics,indent=2,allow_nan=False))

if __name__ == '__main__':
    main()

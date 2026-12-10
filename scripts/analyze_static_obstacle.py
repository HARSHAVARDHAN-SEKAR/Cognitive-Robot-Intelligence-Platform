#!/usr/bin/env python3
"""Offline CRIP static-box navigation evaluation; no ROS publication."""
import argparse
import csv
import json
import math
from pathlib import Path


def clearance(x, y, cx, cy, width, depth, radius):
    """Signed point-to-axis-aligned-box distance minus nominal robot radius."""
    qx, qy = abs(x-cx)-width/2, abs(y-cy)-depth/2
    return math.hypot(max(qx, 0), max(qy, 0)) + min(max(qx, qy), 0) - radius


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('bag', nargs='?')
    p.add_argument('--out')
    p.add_argument('--box', nargs=4, type=float, default=[1.7, 2.2, .6, .6], metavar=('X','Y','WIDTH','DEPTH'))
    p.add_argument('--radius', type=float, default=.30)
    p.add_argument('--self-test', action='store_true')
    a = p.parse_args()
    if a.self_test:
        assert math.isclose(clearance(1,0,0,0,1,1,.3), .2)
        assert math.isclose(clearance(0,0,0,0,1,1,.3), -.8)
        assert math.isclose(clearance(1,1,0,0,1,1,.3), math.sqrt(.5)-.3)
        print('PASS: synthetic signed-clearance geometry (not Gazebo evidence)')
        return
    if not a.bag or not a.out: p.error('bag and --out are required')
    if not all(map(math.isfinite, [*a.box,a.radius])) or min(*a.box[2:],a.radius)<=0:
        p.error('invalid geometry')
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message
    from collections import Counter
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=a.bag,storage_id='mcap'),rosbag2_py.ConverterOptions('',''))
    types={x.name:x.type for x in reader.get_all_topics_and_types()}
    wanted={'/ground_truth/robot','/brain/explanation','/scan','/safety/audit','/cmd_vel','/plan'}
    required={'/ground_truth/robot','/brain/explanation'}
    if not required<=types.keys(): raise SystemExit('Missing required topics')
    names=sorted(wanted&types.keys())
    reader.set_filter(rosbag2_py.StorageFilter(topics=names))
    classes={k:get_message(types[k]) for k in names}
    poses=[]; events=[]; scans=[]; audits=[]; commands=[]; plans=[]; counts=Counter()
    while reader.has_next():
        topic, data, t=reader.read_next(); m=deserialize_message(data,classes[topic]); counts[topic]+=1
        if topic=='/ground_truth/robot':
            v=m.pose.position
            if m.header.frame_id=='world' and math.isfinite(v.x) and math.isfinite(v.y):
                poses.append((t,m.header.stamp.sec*10**9+m.header.stamp.nanosec,v.x,v.y))
        elif topic=='/brain/explanation': events.append((t,m.data))
        elif topic=='/scan':
            valid=[r for r in m.ranges if math.isfinite(r) and m.range_min<=r<=m.range_max]
            if valid: scans.append((t,min(valid)))
        elif topic=='/safety/audit': audits.append((t,m.data))
        elif topic=='/cmd_vel': commands.append((t,m.linear.x,m.angular.z))
        elif topic=='/plan': plans.append((t,len(m.poses),m.header.frame_id))
    starts=[t for t,s in events if 'navigating to ' in s.lower()]
    ends=[(t,s) for t,s in events if 'mission finished:' in s.lower()]
    if len(starts)!=1 or len(ends)!=1 or ends[0][0]<=starts[0]:
        raise SystemExit('Expected one complete mission; preserve bag and inspect mission events')
    start,end=starts[0],ends[0][0]
    def win(rows): return sorted(r for r in rows if start<=r[0]<=end)
    samples=sorted(win(poses),key=lambda r:r[1])
    if len(samples)<2 or any(b[1]<=a[1] for a,b in zip(samples,samples[1:])):
        raise SystemExit('Insufficient or non-increasing ground-truth samples')
    scored=[(*r,clearance(r[2],r[3],*a.box,a.radius)) for r in samples]
    near=min(scored,key=lambda r:r[-1])
    out=Path(a.out); out.mkdir(parents=True,exist_ok=False)
    def dump(name,header,rows):
        with (out/name).open('w',newline='') as f:
            w=csv.writer(f); w.writerow(header); w.writerows(rows)
    dump('robot_clearance.csv',['receipt_ns','sim_ns','x_m','y_m','nominal_clearance_m'],scored)
    dump('mission_events.csv',['receipt_ns','event'],events)
    dump('scan_min.csv',['receipt_ns','min_valid_range_m'],win(scans))
    dump('audit.csv',['receipt_ns','audit'],win(audits))
    dump('commands.csv',['receipt_ns','v_mps','w_radps'],win(commands))
    dump('plans.csv',['receipt_ns','poses','frame'],win(plans))
    metrics={'mission_end_event':ends[0][1],'mission_receipt_duration_s':(end-start)/1e9,
        'box_xy_width_depth_m':a.box,'nominal_robot_radius_m':a.radius,
        'world_pose_samples':len(scored),'max_pose_gap_sim_s':max(b[1]-a[1] for a,b in zip(samples,samples[1:]))/1e9,
        'sampled_nominal_minimum_clearance_m':near[-1], 'robot_xy_at_min_m':list(near[2:4]),
        'samples_with_nominal_overlap_or_touch':sum(r[-1]<=0 for r in scored),
        'sampled_path_length_m':sum(math.hypot(b[2]-a[2],b[3]-a[3]) for a,b in zip(samples,samples[1:])),
        'minimum_valid_scan_range_m':min((r[1] for r in win(scans)),default=None),
        'scan_samples':len(win(scans)),'plan_samples':len(win(plans)), 'topic_counts':dict(counts),
        'limitations':['Box geometry and position are supplied by the experimenter; verify spawn acknowledgement and no relocation.',
        'Nominal circular robot radius, not exact collision footprint; sampled geometry is not contact sensing or continuous clearance.',
        'Scan minimum may correspond to other obstacles; no obstacle identity inference.',
        'Mission interval uses recorder receipt times; pose gaps use source simulation timestamps.',
        'One simulated mission; no physical robot or certified safety claim.']}
    (out/'metrics.json').write_text(json.dumps(metrics,indent=2,allow_nan=False)+'\n')
    print(json.dumps(metrics,indent=2,allow_nan=False))

if __name__=='__main__': main()

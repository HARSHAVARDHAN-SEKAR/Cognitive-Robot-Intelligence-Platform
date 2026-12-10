#!/usr/bin/env python3
"""Read-only ROS 2 Jazzy MCAP E-stop analysis. Never replay or publish commands."""
import argparse
import bisect
import csv
import json
import math
from collections import Counter, defaultdict
from pathlib import Path

NS = 10**9
CMD_EPS = 1e-6
ODOM_EPS = .01

def moving(row, eps=CMD_EPS):
    return max(abs(v) for v in row[1:]) > eps

def evaluate(streams, engagement_log_ns=None):
    raw, cmd, odom = (sorted(streams[k]) for k in ('raw', 'cmd', 'odom'))
    audit = sorted(streams['audit'])
    requests = sorted(streams['estop'])
    pose = sorted(streams['pose'])
    for stream in (raw, cmd, odom, pose):
        if any(not all(math.isfinite(x) for x in r[1:]) for r in stream):
            raise ValueError('Nonfinite numerical measurement')
    confirmations = [t for t,s in audit if 'external emergency stop engaged' in s.lower() or 'estop:veto' in s.lower()]
    if not confirmations:
        raise ValueError('No matching E-stop veto audit; inspect recorded audit messages')
    t0 = confirmations[0]
    true_requests = [t for t,b in requests if b]
    releases = [t for t,b in requests if not b and t>t0]
    end = releases[0] if releases else max(t for t,*_ in cmd)
    hold = [r for r in cmd if t0+NS//4 <= r[0] < end]
    before = [r for r in cmd if t0-2*NS <= r[0]<t0 and moving(r)]
    # First zero after last observed moving output in the short onset window.
    zeros = [r for r in cmd if before and before[-1][0]<r[0]<=t0+NS and not moving(r)]
    zero_t = zeros[0][0] if zeros else None
    if zero_t is not None and any(moving(r) for r in cmd if zero_t<=r[0]<t0+NS//4):
        zero_t = None
    before_odom = [r for r in odom if t0-2*NS <= r[0]<t0]
    settled = [r for r in odom if t0+NS <= r[0]<end]
    stable_poses = [r for r in pose if t0+NS<=r[0]<end]
    raw_stamps = [r[0] for r in raw]
    overlaps=0
    for r in hold:
        i=bisect.bisect_right(raw_stamps,r[0])-1
        if i>=0 and r[0]-raw[i][0]<=200_000_000 and moving(raw[i]) and not moving(r):
            overlaps+=1
    gaps=[(b[0]-a[0])/NS for a,b in zip(hold,hold[1:])]
    pose_drift=max((math.hypot(r[1]-stable_poses[0][1],r[2]-stable_poses[0][2]) for r in stable_poses),default=None)
    odom_max=max((max(abs(x) for x in r[1:]) for r in settled),default=None)
    report={
        'first_estop_audit_receipt_ns':t0,
        'first_recorded_true_request_receipt_ns':min(true_requests,default=None),
        'request_recorded_after_first_audit': bool(true_requests and min(true_requests)>t0),
        'first_zero_after_last_pre_audit_motion_receipt_ns':zero_t,
        'zero_receipt_minus_engagement_log_ms':(zero_t-engagement_log_ns)/1e6 if zero_t is not None and engagement_log_ns is not None else None,
        'exact_request_to_stop_latency_ms':None,
        'moving_final_commands_in_2s_before_audit':len(before),
        'moving_odometry_samples_in_2s_before_audit':sum(moving(r,ODOM_EPS) for r in before_odom),
        'estop_audit_count':len(confirmations),
        'hold_final_command_samples':len(hold),
        'hold_nonzero_final_commands':sum(moving(r) for r in hold),
        'zero_output_with_recent_nonzero_raw_samples':overlaps,
        'hold_sample_span_s':(hold[-1][0]-hold[0][0])/NS if len(hold)>1 else None,
        'max_hold_command_gap_s':max(gaps,default=None),
        'settled_odometry_samples':len(settled),
        'settled_max_abs_odom_component':odom_max,
        'settled_ground_truth_samples':len(stable_poses),
        'settled_max_planar_drift_m':pose_drift,
        'canceled_event_recorded':any('nav2 result: canceled' in s.lower() for t,s in streams['brain']),
        'mission_failure_event_recorded':any('mission finished: failure' in s.lower() for t,s in streams['brain']),
        'release_recorded':bool(releases),
        'limitations':['Receipt timestamps, not actuator or publisher timestamps; log offset is an approximate cross-stream observation, not exact latency.','Initial E-stop request may be missed during discovery; later repeated true messages cannot establish onset.','Hold analysis excludes first 0.25 s; settled motion excludes first 1 s.','Recent raw/output association is not a causal per-message match.','Sampled simulation evidence only; recorder losses and gaps may hide events.','Velocity component tolerances: command 1e-6, odometry 0.01 (m/s or rad/s).']}
    report['sampled_hold_checks_passed']=bool(len(before)>0 and report['moving_odometry_samples_in_2s_before_audit']>0 and len(hold)>=20 and report['hold_sample_span_s']>=1 and max(gaps,default=math.inf)<=.25 and report['hold_nonzero_final_commands']==0 and overlaps>0 and len(settled)>=20 and odom_max is not None and odom_max<=ODOM_EPS and len(stable_poses)>=10 and pose_drift is not None and pose_drift<=.02)
    return report

def self_test():
    s=defaultdict(list); t=10*NS
    for i in range(-20,101):
        stamp=t+i*100_000_000
        s['cmd'].append((stamp,.2 if i<0 else 0.,0.))
        s['raw'].append((stamp,.2,0.))
        s['odom'].append((stamp,.2 if i<0 else 0.,0.))
        s['pose'].append((stamp,0.,0.))
    s['audit']=[(t+1_000_000,'VETO | estop:veto(external emergency stop engaged)')]
    s['estop']=[(t+200_000_000,True)]
    r=evaluate(s,t); assert r['sampled_hold_checks_passed'] and r['request_recorded_after_first_audit'] and r['exact_request_to_stop_latency_ms'] is None
    s['cmd'][30]=(t+NS,.1,0.)
    assert not evaluate(s,t)['sampled_hold_checks_passed']
    print('PASS: synthetic hold, late discovery and nonzero-output regression tests (not Gazebo evidence)')

def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('bag',nargs='?');p.add_argument('--out',type=Path);p.add_argument('--engagement-log-ns',type=int);p.add_argument('--self-test',action='store_true');a=p.parse_args()
    if a.self_test: self_test();return
    if not a.bag or not a.out: p.error('bag and --out are required')
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message
    reader=rosbag2_py.SequentialReader();reader.open(rosbag2_py.StorageOptions(uri=a.bag,storage_id='mcap'),rosbag2_py.ConverterOptions('',''))
    types={x.name:x.type for x in reader.get_all_topics_and_types()}
    names={'/cmd_vel':'cmd','/cmd_vel_raw':'raw','/odom':'odom','/safety/audit':'audit','/safety/estop':'estop','/ground_truth/robot':'pose','/brain/explanation':'brain'}
    topics=[x for x in names if x in types];reader.set_filter(rosbag2_py.StorageFilter(topics=topics));cls={x:get_message(types[x]) for x in topics};s=defaultdict(list);counts=Counter()
    while reader.has_next():
        topic,data,t=reader.read_next();m=deserialize_message(data,cls[topic]);k=names[topic];counts[topic]+=1
        if k in ('cmd','raw','odom'):
            q=m.twist.twist if k=='odom' else m
            s[k].append((t,q.linear.x,q.linear.y,q.linear.z,q.angular.x,q.angular.y,q.angular.z))
        elif k=='pose':
            if m.header.frame_id!='world': raise ValueError('Unexpected ground truth frame')
            s[k].append((t,m.pose.position.x,m.pose.position.y))
        else: s[k].append((t,m.data))
    report=evaluate(s,a.engagement_log_ns);report['topic_counts']=dict(counts)
    a.out.mkdir(parents=True,exist_ok=False)
    for k,rows in s.items():
        with (a.out/f'{k}.csv').open('w',newline='') as f:
            w=csv.writer(f); w.writerow(['receipt_ns']+(['linear_x','linear_y','linear_z','angular_x','angular_y','angular_z'] if k in ('cmd','raw','odom') else ['x_m','y_m'] if k=='pose' else ['data']));w.writerows(sorted(rows))
    result=json.dumps(report,indent=2,allow_nan=False);(a.out/'metrics.json').write_text(result+'\n');print(result)

if __name__=='__main__': main()

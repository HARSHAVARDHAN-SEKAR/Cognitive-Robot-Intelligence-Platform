#!/usr/bin/env python3
"""Simulation-only CRIP paired-phase benchmark helper. Run inside ROS Jazzy.
start: submit one mission at a repeatable observed pedestrian phase.
score: read MCAP risk telemetry; no playback or publication.
"""
import argparse
import collections
import json
import math
import time
from pathlib import Path

VALID = {'clear', 'proximity_slow', 'proximity_hold'}

def valid_risk(r, mode):
    return (r.get('mode') == mode and r.get('reason') in VALID
            and all(isinstance(r.get(k), (int, float)) and math.isfinite(r[k])
                    for k in ('current_m', 'predicted_m', 'scale', 'applied_scale')))

def crossing(old, new):
    # Crossing x=0 in positive x direction, within a small overshoot window.
    return old is not None and old < 0 <= new <= .25

def start(mode):
    import rclpy
    from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
    from geometry_msgs.msg import PoseStamped
    from tf2_msgs.msg import TFMessage
    from std_msgs.msg import Bool, String
    from crip_interfaces.srv import PlanMission
    rclpy.init()
    node = rclpy.create_node('crip_benchmark_phase_trigger')
    state = {'estop': None, 'robot': None, 'risk': None, 'last_x': None, 'phase': None}
    def robot(msg):
        if msg.header.frame_id == 'world':
            p = msg.pose.position
            state['robot'] = (time.monotonic(), p.x, p.y)
    def risk(msg):
        try: state['risk'] = (time.monotonic(), json.loads(msg.data))
        except (ValueError, TypeError): state['risk'] = None
    def estop(msg): state['estop'] = msg.data
    def actor(msg):
        for tr in msg.transforms:
            if tr.header.frame_id != 'world' or tr.child_frame_id != 'campus_pedestrian': continue
            p = tr.transform.translation
            if not (math.isfinite(p.x) and math.isfinite(p.y)): continue
            if crossing(state['last_x'], p.x) and abs(p.y-2.2)<.1:
                state['phase'] = (time.monotonic(), p.x, p.y,
                                  tr.header.stamp.sec*10**9+tr.header.stamp.nanosec)
            state['last_x'] = p.x
    qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                     reliability=ReliabilityPolicy.RELIABLE)
    node.create_subscription(Bool,'/safety/estop_state',estop,qos)
    node.create_subscription(PoseStamped,'/ground_truth/robot',robot,10)
    node.create_subscription(TFMessage,'/ground_truth/pedestrians',actor,10)
    node.create_subscription(String,'/experiment/predictive_risk',risk,10)
    cli = node.create_client(PlanMission,'/llm_brain/plan_mission')
    try:
        if not cli.wait_for_service(timeout_sec=5): raise RuntimeError('Mission service unavailable')
        print('Waiting for fresh world poses, valid risk, E-stop clear and positive-x crossing at x=0.',flush=True)
        until = time.monotonic()+60
        while time.monotonic()<until and rclpy.ok():
            rclpy.spin_once(node,timeout_sec=.05)
            now=time.monotonic(); p=state['robot']; r=state['risk']; a=state['phase']
            if state['estop'] is not False or p is None or r is None or a is None: continue
            if now-p[0]>.75 or now-r[0]>.75 or now-a[0]>.2: continue
            if math.hypot(p[1],p[2])>.15: raise RuntimeError('Robot not at origin. Reset simulation before trial.')
            if not valid_risk(r[1],mode): continue
            print(json.dumps({'mode':mode,'actor_phase_xy_m':list(a[1:3]),'actor_phase_sim_ns':a[3], 'robot_xy_m':list(p[1:3]),'risk':r[1]},indent=2),flush=True)
            fut=cli.call_async(PlanMission.Request(mission='go to the charging station'))
            rclpy.spin_until_future_complete(node,fut,timeout_sec=15)
            if not fut.done(): raise RuntimeError('Mission response timeout; verify action state before retrying')
            res=fut.result();print(res,flush=True)
            return 0 if res.accepted else 2
        raise RuntimeError('No valid phase trigger in 60 s; inspect actor, clock, E-stop and risk. No mission sent.')
    finally:
        node.destroy_node()
        if rclpy.ok(): rclpy.shutdown()

def score(bag,out,mode):
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from std_msgs.msg import String
    reader=rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=bag,storage_id='mcap'),rosbag2_py.ConverterOptions('',''))
    types={x.name:x.type for x in reader.get_all_topics_and_types()}
    topics=['/brain/explanation','/experiment/predictive_risk']
    if not all(types.get(t)=='std_msgs/msg/String' for t in topics): raise RuntimeError('Missing required String topics')
    reader.set_filter(rosbag2_py.StorageFilter(topics=topics))
    starts=[];ends=[]; rows=[]
    while reader.has_next():
        topic,data,t=reader.read_next(); s=deserialize_message(data,String).data
        if topic==topics[0]:
            if 'navigating to ' in s.lower(): starts.append(t)
            if 'mission finished:' in s.lower(): ends.append((t,s))
        else: rows.append((t,json.loads(s)))
    if len(starts)!=1 or len(ends)!=1 or ends[0][0]<=starts[0]: raise RuntimeError('Need exactly one complete mission per bag')
    rows=[r for t,r in rows if starts[0]<=t<=ends[0][0]]
    if not rows or any(r.get('mode')!=mode for r in rows): raise RuntimeError('No risk telemetry or mixed modes within mission')
    reasons=collections.Counter(r.get('reason','unknown') for r in rows)
    valid=sum(valid_risk(r,mode) for r in rows)
    moving=[r for r in rows if abs(r['candidate_v'])>1e-6 or abs(r['candidate_w'])>1e-6]
    reduced=[r for r in moving if r['applied_scale']<1-1e-9]
    hold=[r for r in reduced if r['applied_scale']<=1e-9]
    report={'mode':mode,'mission_end_event':ends[0][1],'risk_samples':len(rows),'valid_risk_samples':valid,'invalid_risk_samples':len(rows)-valid,'reasons':dict(reasons),'nonzero_candidate_samples':len(moving),'reduced_moving_candidate_samples':len(reduced),'held_moving_candidate_samples':len(hold),'proximity_reductions':sum(r['reason'] in ('proximity_hold','proximity_slow') for r in reduced),'missing_or_invalid_reductions':sum(not valid_risk(r,mode) for r in reduced),'limitations':['Samples, not independent intervention events or continuous durations','Simulator ground truth; not sensor tracking or physical clearance','Receipt-time mission interval; no latency claim']}
    out=Path(out);out.mkdir(parents=True,exist_ok=True)
    (out/'governor_metrics.json').write_text(json.dumps(report,indent=2,allow_nan=False)+'\n')
    print(json.dumps(report,indent=2,allow_nan=False))
    return 0

def main():
    p=argparse.ArgumentParser(description=__doc__);sub=p.add_subparsers(dest='cmd',required=True)
    s=sub.add_parser('start');s.add_argument('--mode',choices=['shadow','active'],required=True)
    s=sub.add_parser('score');s.add_argument('bag');s.add_argument('--mode',choices=['shadow','active'],required=True);s.add_argument('--out',required=True)
    sub.add_parser('self-test')
    a=p.parse_args()
    if a.cmd=='self-test':
        assert crossing(-.1,.05) and not crossing(.1,.05) and not crossing(-.1,.4)
        r={'mode':'active','reason':'clear','current_m':2.,'predicted_m':1.5,'scale':1.,'applied_scale':1.}
        assert valid_risk(r,'active') and not valid_risk(r,'shadow')
        r['reason']='no_paired_pose';assert not valid_risk(r,'active')
        print('PASS: synthetic phase and risk validation (not ROS evidence)');return 0
    return start(a.mode) if a.cmd=='start' else score(a.bag,a.out,a.mode)
if __name__=='__main__': raise SystemExit(main())

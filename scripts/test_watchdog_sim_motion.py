#!/usr/bin/env python3
"""Bounded simulated watchdog regression. Only for isolated CRIP Gazebo domain 78.
Publish low-speed raw commands, cease publication, observe actual motion and hold.
No synthetic sensors and no publication to /cmd_vel.
"""
import argparse
import csv
import json
import math
import os
import time
from pathlib import Path


def score(rows, cut, start):
    # rows: wall receipt, most recent received simulation clock, components.
    output, odom, pose, audit = (rows[k] for k in ('output','odom','pose','audit'))
    before = [r for r in output if cut[0]-.5 <= r[0] <= cut[0]]
    moving = lambda r: max(abs(r[2]), abs(r[3])) > 1e-6
    after = [r for r in output if r[0] > cut[0]]
    zeros = [r for r in after if not moving(r)]
    first = zeros[0] if zeros else None
    settle = cut[0] + 1.5
    held = [r for r in output if r[0] >= settle]
    still = [r for r in odom if r[0] >= settle]
    truth = [r for r in pose if r[0] >= settle]
    preposes = [r for r in pose if start[0] <= r[0] <= cut[0]]
    displacement = (math.hypot(preposes[-1][2]-preposes[0][2],preposes[-1][3]-preposes[0][3]) if len(preposes)>1 else None)
    drift = max((math.hypot(r[2]-truth[0][2],r[3]-truth[0][3]) for r in truth),default=None)
    odom_max = max((max(abs(r[2]),abs(r[3])) for r in still),default=None)
    wall = first[0]-cut[0] if first else None
    sim = first[1]-cut[1] if first else None
    wa = sum('watchdog stop (no command)' in r[2].lower() and r[0] > cut[0] for r in audit)
    later_nonzero = sum(moving(r) for r in after if first and r[0]>=first[0])
    hold_span = held[-1][0]-held[0][0] if len(held)>1 else 0.
    passed = (any(moving(r) for r in before) and displacement is not None and displacement>=.05
              and sim is not None and .35<=sim<=.8 and wa>0 and len(held)>=10
              and later_nonzero==0 and hold_span>=1 and len(still)>=10 and len(truth)>=5
              and odom_max is not None and odom_max<=.01 and drift is not None and drift<=.02)
    return dict(passed=bool(passed),configured_timeout_sim_s=.5,
                first_zero_receipt_after_last_publish_wall_s=wall,
                approximate_sim_clock_difference_s=sim,
                pre_cut_moving_output_samples=sum(moving(r) for r in before),
                pre_cut_sampled_world_displacement_m=displacement,
                watchdog_audit_samples=wa,nonzero_outputs_after_first_zero=later_nonzero,
                settled_output_samples=len(held),settled_output_span_wall_s=hold_span,
                settled_odom_samples=len(still),settled_max_abs_odom_component=odom_max,
                settled_world_pose_samples=len(truth),settled_max_planar_drift_m=drift,
                limitations=['Simulation only; nominal watchdog uses simulation clock.',
                'Sim clock difference uses latest clock received locally at publication and output receipt; not exact input-to-actuator latency.',
                'Physical braking and paused-clock behavior not validated; sampled motion only.'])


def self_test():
    rows={'output':[(1.9,1.9,.1,0),(2.,2.,.1,0)]+[(2.52+i*.05,2.52+i*.05,0,0) for i in range(60)],
          'odom':[(3.5+i*.05,3.5+i*.05,0,0) for i in range(40)],
          'pose':[(0.,0.,0.,0.),(1.9,1.9,.15,0.)]+[(3.5+i*.1,3.5+i*.1,.2,0.) for i in range(20)],
          'audit':[(2.52,2.52,'watchdog stop (no command)')]}
    assert score(rows,(2.,2.),(0.,0.))['passed']
    rows['output'].append((5.5,5.5,.1,0.))
    assert not score(rows,(2.,2.),(0.,0.))['passed']
    print('PASS: synthetic motion/hold scoring (not Gazebo evidence)')


def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--out'); ap.add_argument('--self-test',action='store_true'); a=ap.parse_args()
    if a.self_test: self_test(); return 0
    if os.environ.get('ROS_DOMAIN_ID')!='78' or os.environ.get('GZ_PARTITION')!='crip_watchdog_78':
        raise SystemExit('Refusing: isolated simulation domain/partition required')
    if not a.out: ap.error('--out required')
    out=Path(a.out); out.mkdir(parents=True,exist_ok=False)
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, qos_profile_sensor_data
    from geometry_msgs.msg import Twist, PoseStamped
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import LaserScan
    from rosgraph_msgs.msg import Clock
    from std_msgs.msg import String, Bool
    rclpy.init(); node=Node('watchdog_sim_probe')
    t0=time.monotonic(); now=lambda:time.monotonic()-t0
    rows={k:[] for k in ('output','odom','pose','audit','input','clock')}
    state={'clock':None,'clock_wall':-100.,'scan_wall':-100.,'front':None,'estop':None}
    def clock(m):
        v=m.clock.sec+m.clock.nanosec/1e9
        state.update(clock=v,clock_wall=now()); rows['clock'].append((now(),v))
    def scan(m):
        front=[r for i,r in enumerate(m.ranges) if abs(m.angle_min+i*m.angle_increment)<math.pi/4 and not math.isnan(r) and r>=m.range_min]
        state.update(scan_wall=now(),front=min(front) if front else None)
    def pose(m):
        if m.header.frame_id=='world': rows['pose'].append((now(),state['clock'],m.pose.position.x,m.pose.position.y))
    def vel(key,v,w):
        if state['clock'] is not None: rows[key].append((now(),state['clock'],v,w))
    def audit(m): rows['audit'].append((now(),state['clock'],m.data))
    def estop(m): state['estop']=m.data
    subs=[node.create_subscription(Clock,'/clock',clock,qos_profile_sensor_data),node.create_subscription(LaserScan,'/scan',scan,qos_profile_sensor_data),node.create_subscription(PoseStamped,'/ground_truth/robot',pose,10),node.create_subscription(Odometry,'/odom',lambda m:vel('odom',m.twist.twist.linear.x,m.twist.twist.angular.z),qos_profile_sensor_data),node.create_subscription(Twist,'/cmd_vel',lambda m:vel('output',m.linear.x,m.angular.z),10),node.create_subscription(String,'/safety/audit',audit,10),node.create_subscription(Bool,'/safety/estop_state',estop,QoSProfile(depth=1,reliability=ReliabilityPolicy.RELIABLE,durability=DurabilityPolicy.TRANSIENT_LOCAL))]
    stop=node.create_publisher(Bool,'/safety/estop',10)
    raw=None; driving=False; report={'passed':False}
    def spin(seconds):
        end=now()+seconds
        while rclpy.ok() and now()<end: rclpy.spin_once(node,timeout_sec=.01)
    def check(expected):
        pubs=node.get_publishers_info_by_topic('/cmd_vel')
        if len(pubs)!=1 or pubs[0].node_name!='safety_supervisor': raise RuntimeError('Expected sole safety supervisor output publisher')
        sources=node.get_publishers_info_by_topic('/cmd_vel_raw')
        if len(sources)!=expected or (expected and sources[0].node_name!=node.get_name()): raise RuntimeError('Unexpected raw command publisher')
        if state['clock'] is None or now()-state['clock_wall']>.5 or now()-state['scan_wall']>.5: raise RuntimeError('Clock or scan missing/stale')
        if state['estop'] is not False: raise RuntimeError('E-stop not confirmed clear')
        if state['front'] is None or state['front']<1.: raise RuntimeError('Insufficient forward clearance')
        if not rows['pose'] or now()-rows['pose'][-1][0]>.5 or not rows['odom'] or now()-rows['odom'][-1][0]>.5: raise RuntimeError('World pose or odom stale')
        if math.hypot(*rows['pose'][-1][2:])>.6: raise RuntimeError('Robot outside bounded test region')
    try:
        spin(5.)
        check(0)
        if math.hypot(*rows['pose'][-1][2:])>.1: raise RuntimeError('Robot not near origin')
        if not rows['output'] or any(max(abs(r[2]),abs(r[3]))>1e-6 for r in rows['output'] if r[0]>now()-1.): raise RuntimeError('Nonzero or missing startup output')
        raw=node.create_publisher(Twist,'/cmd_vel_raw',10); spin(1.); check(1)
        if raw.get_subscription_count()!=1: raise RuntimeError('Expected sole raw-command subscriber')
        start=(now(),state['clock']); next_send=now(); driving=True
        print('Publishing bounded 0.10 m/s raw command for 3 wall seconds',flush=True)
        while rclpy.ok() and now()<start[0]+3.:
            rclpy.spin_once(node,timeout_sec=.01)
            if now()>=next_send:
                check(1); m=Twist(); m.linear.x=.1; raw.publish(m)
                rows['input'].append((now(),state['clock'])); next_send=now()+.1
        if not rows['input']: raise RuntimeError('No commands published')
        cut=rows['input'][-1]; print('Command stream stopped; observing watchdog without publishing a zero command',flush=True)
        spin(4.); check(1)
        report=score(rows,cut,start); report.update(test='isolated Gazebo robot motion watchdog',ros_domain_id=78,last_publish=cut,drive_start=start)
        driving=False
    except Exception as exc:
        report['error']=str(exc)
    finally:
        # Only after measurement, or immediately on exception; no release.
        if rclpy.ok():
            for _ in range(3): stop.publish(Bool(data=True)); spin(.1)
        headers={'output':['wall_s','clock_s','v','w'],'odom':['wall_s','clock_s','v','w'],'pose':['wall_s','clock_s','x','y'],'audit':['wall_s','clock_s','audit'],'input':['wall_s','clock_s'],'clock':['wall_s','clock_s']}
        for k,data in rows.items():
            with (out/(k+'.csv')).open('w',newline='') as f: w=csv.writer(f); w.writerow(headers[k]); w.writerows(data)
        (out/'metrics.json').write_text(json.dumps(report,indent=2)+'\n'); print(json.dumps(report,indent=2))
        node.destroy_node()
        if rclpy.ok(): rclpy.shutdown()
    return 0 if report['passed'] else 1

if __name__=='__main__': raise SystemExit(main())

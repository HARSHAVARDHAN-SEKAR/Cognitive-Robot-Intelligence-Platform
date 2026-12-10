#!/usr/bin/env python3
"""Offline, simulation-only interaction analysis for one complete CRIP mission.
No ROS publishing, command control, or bag replay. Uses exact paired ECM stamps.
"""
import argparse
import bisect
import csv
import json
import math
from pathlib import Path
from collections import Counter

NS = 1_000_000_000
WINDOW = NS // 2
HORIZON = NS
MAX_GAP = NS // 4

def distance(a, b):
    return math.hypot(a[0]-b[0], a[1]-b[1])

def interp(rows, stamps, t):
    i = bisect.bisect_left(stamps, t)
    if i < len(rows) and stamps[i] == t:
        return rows[i][1:]
    if i == 0 or i == len(rows) or stamps[i]-stamps[i-1] > MAX_GAP:
        return None
    u = (t-stamps[i-1])/(stamps[i]-stamps[i-1])
    return tuple(a+u*(b-a) for a,b in zip(rows[i-1][1:],rows[i][1:]))

def predict(row, past):
    # Positions [actor x,y, robot x,y] in world frame; 0.5 s history.
    a, r = row[1:3], row[3:5]
    va = tuple((x-y)/0.5 for x,y in zip(a,past[:2]))
    vr = tuple((x-y)/0.5 for x,y in zip(r,past[2:]))
    p = tuple(x-y for x,y in zip(a,r))
    v = tuple(x-y for x,y in zip(va,vr))
    vv = sum(x*x for x in v)
    tca = max(0., min(1., -sum(x*y for x,y in zip(p,v))/vv)) if vv>1e-12 else 0.
    return math.hypot(*(x+tca*y for x,y in zip(p,v))), tca, va, vr

def evaluate(rows, threshold):
    stamps = [r[0] for r in rows]
    if any(b<=a for a,b in zip(stamps,stamps[1:])):
        raise ValueError('Non-increasing simulation timestamps')
    if not all(math.isfinite(x) for r in rows for x in r[1:]):
        raise ValueError('Non-finite position')
    results=[]
    counts=Counter()
    last=None
    for i,row in enumerate(rows):
        t=row[0]
        if last is not None and t-last<WINDOW: continue
        # Only samples at or before origin are used for estimation.
        past=interp(rows, stamps, t-WINDOW)
        if past is None: continue
        left=bisect.bisect_right(stamps,t-WINDOW)-1
        if left<0 or any(b-a>MAX_GAP for a,b in zip(stamps[left:i],stamps[left+1:i+1])): continue
        last=t
        d=distance(row[1:3],row[3:5])
        pred,tca,va,vr=predict(row,past)
        warn=pred<=threshold
        # Verify future window coverage. Include interpolated endpoint, no extrapolation.
        end=interp(rows,stamps,t+HORIZON)
        j=bisect.bisect_left(stamps,t+HORIZON)
        truth=None
        if end is not None and j<len(rows) and all(b-a<=MAX_GAP for a,b in zip(stamps[i:j],stamps[i+1:j+1])):
            truth=min([distance(q[1:3],q[3:5]) for q in rows[i:j]]+[distance(end[:2],end[2:])])
            positive=truth<=threshold
            counts['TP' if warn and positive else 'FP' if warn else 'FN' if positive else 'TN']+=1
            counts['advance_warning_origins']+=int(warn and positive and d>threshold)
        results.append((t,d,pred,tca,*va,*vr,int(warn),truth,None if truth is None else int(truth<=threshold)))
    return results, counts

def write_csv(path,header,rows):
    with path.open('w',newline='') as f:
        w=csv.writer(f);w.writerow(header);w.writerows(rows)

def self_test():
    # Actor and robot approach each other at 0.5 m/s each.
    rows=[(i*100_000_000,2-.05*i,0.,.05*i,0.) for i in range(31)]
    p,t,_,_=predict(rows[10],rows[5][1:]); assert abs(p)<1e-9 and abs(t-1)<1e-9
    r,c=evaluate(rows,.8); assert c['TP']>0 and c['advance_warning_origins']>0
    assert c['FP']==0 and c['FN']==0
    assert interp(rows,[x[0] for x in rows],-1) is None
    assert interp([rows[0],rows[10]],[0,NS],WINDOW) is None
    print('PASS: synthetic approach, warning classification, gap and bounds tests (not Gazebo evidence)')

def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('bag',nargs='?');ap.add_argument('--out',type=Path);ap.add_argument('--threshold',type=float,default=.8);ap.add_argument('--self-test',action='store_true')
    a=ap.parse_args()
    if a.self_test: self_test();return 0
    if not a.bag or a.out is None or not math.isfinite(a.threshold) or a.threshold<=0: ap.error('bag, --out and positive finite --threshold required')
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message
    reader=rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=a.bag,storage_id='mcap'),rosbag2_py.ConverterOptions('',''))
    types={x.name:x.type for x in reader.get_all_topics_and_types()}
    required={'/ground_truth/pedestrians','/ground_truth/robot','/brain/explanation'}
    if not required<=types.keys(): raise SystemExit('Missing required topics: '+str(required-types.keys()))
    topics=sorted(required|({'/cmd_vel','/cmd_vel_raw','/odom','/safety/audit','/perception/front_range'}&types.keys()))
    reader.set_filter(rosbag2_py.StorageFilter(topics=topics)); cls={k:get_message(types[k]) for k in topics}
    actor={};robot={};events=[];signals=[]; counts=Counter()
    def ns(t): return t.sec*NS+t.nanosec
    def insert(store,t,receipt,x,y):
        if not math.isfinite(x) or not math.isfinite(y): raise ValueError('Nonfinite pose')
        if store and t<=next(reversed(store)): raise ValueError('Duplicate/non-increasing pose stamp; record one simulation session')
        store[t]=(receipt,x,y)
    while reader.has_next():
        topic,data,receipt=reader.read_next();m=deserialize_message(data,cls[topic]);counts[topic]+=1
        if topic=='/ground_truth/pedestrians':
            for tr in m.transforms:
                if tr.child_frame_id!='campus_pedestrian': continue
                if tr.header.frame_id!='world': raise ValueError('Unexpected actor frame')
                q=tr.transform.translation;insert(actor,ns(tr.header.stamp),receipt,q.x,q.y)
        elif topic=='/ground_truth/robot':
            if m.header.frame_id!='world': raise ValueError('Unexpected robot frame')
            q=m.pose.position;insert(robot,ns(m.header.stamp),receipt,q.x,q.y)
        elif topic=='/brain/explanation': events.append((receipt,m.data))
        elif topic in ('/cmd_vel','/cmd_vel_raw'): signals.append((receipt,topic,m.linear.x,m.angular.z,''))
        elif topic=='/odom': signals.append((receipt,topic,m.twist.twist.linear.x,m.twist.twist.angular.z,''))
        elif topic=='/safety/audit': signals.append((receipt,topic,'','',m.data))
        elif topic=='/perception/front_range': signals.append((receipt,topic,'','',str(m.data)))
    starts=[t for t,s in events if 'navigating to ' in s.lower()]; ends=[(t,s) for t,s in events if 'mission finished:' in s.lower()]
    if len(starts)!=1 or len(ends)!=1 or ends[0][0]<=starts[0]: raise SystemExit('Expected exactly one complete brain mission; do not score this bag')
    start,end=starts[0],ends[0][0]
    A={t for t,v in actor.items() if start<=v[0]<=end};R={t for t,v in robot.items() if start<=v[0]<=end}
    rows=[(t,*actor[t][1:],*robot[t][1:]) for t in sorted(A&R)]
    if len(rows)<2: raise SystemExit('Insufficient matched world poses within mission')
    scores,c=evaluate(rows,a.threshold)
    ds=[distance(r[1:3],r[3:5]) for r in rows]; k=min(range(len(ds)),key=ds.__getitem__)
    gaps=[(b[0]-a0[0])/NS for a0,b in zip(rows,rows[1:])]
    n=sum(c[x] for x in ('TP','FP','FN','TN'))
    report={'mission_end_event':ends[0][1],'mission_receipt_duration_s':(end-start)/NS,'actor_samples_in_mission':len(A),'robot_samples_in_mission':len(R),'exact_paired_samples':len(rows),'pair_fraction_of_union':len(rows)/len(A|R),'paired_sim_span_s':(rows[-1][0]-rows[0][0])/NS,'maximum_pair_gap_s':max(gaps),'sampled_minimum_center_separation_m':ds[k],'minimum_separation_sim_ns':rows[k][0],'actor_xy_at_min_m':list(rows[k][1:3]),'robot_xy_at_min_m':list(rows[k][3:5]),'robot_sampled_path_length_m':sum(distance(x[3:5],y[3:5]) for x,y in zip(rows,rows[1:])),'threshold_center_m':a.threshold,'samples_at_or_below_threshold':sum(d<=a.threshold for d in ds),'prediction_horizon_s':1.,'prediction_origins':len(scores),'scored_origins':n,'unscored_origins':len(scores)-n,'warning_confusion':{x:c[x] for x in ('TP','FP','FN','TN')},'advance_warning_origins':c['advance_warning_origins'],'precision':c['TP']/(c['TP']+c['FP']) if c['TP']+c['FP'] else None,'recall':c['TP']/(c['TP']+c['FN']) if c['TP']+c['FN'] else None,'topic_counts':dict(counts),'limitations':['Simulator actor root to robot model origin, not body-surface clearance or contact','Exact matched ECM timestamps; actor rendering latency unknown','Mission bounded by bag receipt events; clock domains not subtracted','Constant velocity for both entities; predictions use only current and past positions; offline shadow analysis, not a live safety intervention','Observed minimum is sampled (interpolated endpoint for forecast scoring), not continuous truth','0.8 m default is an experimental center-distance threshold, not certified safety distance','Overlapping origins are not independent; one route and mission']}
    a.out.mkdir(parents=True,exist_ok=False)
    write_csv(a.out/'paired_world_poses.csv',['sim_ns','actor_x_m','actor_y_m','robot_x_m','robot_y_m','center_separation_m'],[(*r,d) for r,d in zip(rows,ds)])
    write_csv(a.out/'risk_predictions.csv',['origin_sim_ns','current_center_m','predicted_min_center_m','predicted_tca_s','actor_vx','actor_vy','robot_vx','robot_vy','warning','observed_min_center_m','observed_threshold_event'],scores)
    write_csv(a.out/'mission_events.csv',['receipt_ns','event'],events)
    write_csv(a.out/'signals.csv',['receipt_ns','topic','linear_mps','angular_radps','data'],[s for s in signals if start<=s[0]<=end])
    (a.out/'metrics.json').write_text(json.dumps(report,indent=2,allow_nan=False)+'\n')
    print(json.dumps(report,indent=2,allow_nan=False));return 0

if __name__=='__main__': raise SystemExit(main())

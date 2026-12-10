#!/usr/bin/env python3
"""Offline single-target LiDAR tracking, stationary robot, independent truth scoring.
Use two MCAP bags in one stationary simulation: empty scene, then one actor.
Ground truth is used ONLY to evaluate tracks and verify the stationary setup.
No commands, ROS publishers, semantic classification or navigation integration.
"""
import argparse
import bisect
import csv
import json
import math
from pathlib import Path
from statistics import median

NS = 1_000_000_000
MOUNT_X = 0.15  # base_footprint -> lidar_link, from CRIP URDF; zero planar yaw

def usable(r, lo, hi):
    if math.isinf(r) and r > 0:
        return hi
    return r if math.isfinite(r) and lo <= r <= hi else None

def background(scans):
    if len(scans) < 20:
        raise ValueError('Need at least 20 calibration scans')
    n = len(scans[0][3])
    result = []
    for i in range(n):
        vals = [usable(s[3][i], s[4], s[5]) for s in scans]
        vals = [v for v in vals if v is not None]
        result.append(median(vals) if len(vals) >= .8*len(scans) else None)
    return result

def clusters(scan, bg):
    _, amin, inc, ranges, lo, hi = scan
    groups = []; group = []
    for i,r in enumerate(ranges):
        valid = (math.isfinite(r) and max(lo,.5) <= r <= min(hi,6.)
                 and bg[i] is not None and bg[i]-r >= .25)
        if not valid:
            if group: groups.append(group); group=[]
            continue
        a=amin+i*inc; p=(r*math.cos(a),r*math.sin(a))
        if group and math.dist(p,group[-1]) > .22:
            groups.append(group); group=[]
        group.append(p)
    if group: groups.append(group)
    # Merge clusters split at the +/- pi seam when endpoints are adjacent.
    if len(groups)>1 and math.dist(groups[-1][-1],groups[0][0]) <= .22:
        groups[0]=groups[-1]+groups[0]; groups.pop()
    return [(sum(x for x,y in g)/len(g),sum(y for x,y in g)/len(g),len(g))
            for g in groups if len(g)>=2 and math.dist(g[0],g[-1])<=.85]

class Tracker:
    def __init__(self): self.state=None; self.id=0
    def update(self,t,candidates):
        if self.state is not None:
            pt,x,y,vx,vy=self.state; dt=(t-pt)/NS
            if not 0<dt<=.6: self.state=None
        if self.state is None:
            if not candidates: return None
            c=max(candidates,key=lambda p:p[2]); self.id+=1
            self.state=(t,c[0],c[1],0.,0.)
        else:
            pt,x,y,vx,vy=self.state; dt=(t-pt)/NS
            pred=(x+vx*dt,y+vy*dt)
            if not candidates: return None
            c=min(candidates,key=lambda p:math.dist(p[:2],pred))
            if math.dist(c[:2],pred)>.75: return None
            # Smoothed finite difference; output observed centroid, no hallucinated coasting.
            vx=.5*vx+.5*(c[0]-x)/dt; vy=.5*vy+.5*(c[1]-y)/dt
            speed=math.hypot(vx,vy)
            if speed>2.: vx*=2./speed; vy*=2./speed
            self.state=(t,c[0],c[1],vx,vy)
        return self.id,*self.state[1:],c[2]

def stamp(h): return h.stamp.sec*NS+h.stamp.nanosec

def load(path):
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message
    reader=rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(path),storage_id='mcap'),rosbag2_py.ConverterOptions('',''))
    types={x.name:x.type for x in reader.get_all_topics_and_types()}
    wanted={'/scan','/ground_truth/robot','/ground_truth/pedestrians'}
    classes={k:get_message(v) for k,v in types.items() if k in wanted}
    scans=[]; robot=[]; actor=[]
    while reader.has_next():
        topic,data,_=reader.read_next()
        if topic not in classes: continue
        m=deserialize_message(data,classes[topic])
        if topic=='/scan':
            if m.header.frame_id!='lidar_link': raise ValueError('Unexpected scan frame '+m.header.frame_id)
            scans.append((stamp(m.header),float(m.angle_min),float(m.angle_increment),list(m.ranges),float(m.range_min),float(m.range_max)))
        elif topic=='/ground_truth/robot':
            if m.header.frame_id!='world': raise ValueError('Unexpected robot frame')
            p=m.pose.position; q=m.pose.orientation
            yaw=math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
            robot.append((stamp(m.header),p.x,p.y,yaw))
        else:
            for tf in m.transforms:
                if tf.header.frame_id=='world' and tf.child_frame_id=='campus_pedestrian':
                    p=tf.transform.translation; actor.append((stamp(tf.header),p.x,p.y))
    for seq in (scans,robot,actor):
        if any(b[0]<=a[0] for a,b in zip(seq,seq[1:])): raise ValueError('Non-increasing source timestamps; check bag and resets')
    return scans,robot,actor

def nearest(rows,t,max_ns=120_000_000):
    i=bisect.bisect_left(rows,(t,)); candidates=rows[max(0,i-1):i+1]
    if not candidates: return None
    a=min(candidates,key=lambda p:abs(p[0]-t))
    return a if abs(a[0]-t)<=max_ns else None

def lidar_truth(robot,actor):
    _,rx,ry,yaw=robot; _,ax,ay=actor
    dx=ax-rx; dy=ay-ry; c=math.cos(yaw); s=math.sin(yaw)
    return c*dx+s*dy-MOUNT_X,-s*dx+c*dy

def csv_write(path,header,rows):
    with path.open('w',newline='') as f:
        w=csv.writer(f); w.writerow(header); w.writerows(rows)

def run(a):
    b,br,ba=load(a.background); s,sr,sa=load(a.actor)
    if ba or not sa or len(b)<40 or len(s)<20 or len(br)<20 or len(sr)<20:
        raise ValueError('Need empty calibration bag and actor bag, both with scans and robot truth, actor bag with actor truth')
    if b[-1][0]>=s[0][0]: raise ValueError('Record background then actor in same simulation session')
    signature=lambda x:(len(x[3]),x[1],x[2],x[4],x[5])
    if any(signature(x)!=signature(b[0]) for x in b+s): raise ValueError('Scan geometry changed')
    all_robot=br+sr
    if any(not all(math.isfinite(v) for v in row[1:]) for row in all_robot+sa): raise ValueError('Nonfinite truth')
    _,x0,y0,yaw0=br[0]
    drift=max(math.hypot(x-x0,y-y0) for _,x,y,_ in all_robot)
    yawdrift=max(abs(math.atan2(math.sin(y-yaw0),math.cos(y-yaw0))) for _,_,_,y in all_robot)
    if drift>.02 or yawdrift>.02: raise ValueError('Robot moved; stationary background assumption invalid')
    ncal=int(len(b)*.7); bg=background(b[:ncal]); holdout=b[ncal:]
    # No truth input to candidate generation or tracker association.
    holdout_tracker=Tracker(); negatives=sum(holdout_tracker.update(scan[0],clusters(scan,bg)) is not None for scan in holdout)
    tracker=Tracker(); tracks=[]; eval_rows=[]; errors=[]; total=0; detected=0; matched=0; no_truth=0
    for scan in s:
        t=scan[0]; cs=clusters(scan,bg); est=tracker.update(t,cs)
        if est: tracks.append((t,*est))
        r=nearest(sr,t); target=nearest(sa,t)
        if r is None or target is None:
            no_truth+=1; continue
        tx,ty=lidar_truth(r,target); total+=1
        err=math.dist(est[1:3],(tx,ty)) if est else None
        if err is not None:
            detected+=1; errors.append(err); matched+=err<=.5
        eval_rows.append((t,tx,ty,est[0] if est else '',est[1] if est else '',est[2] if est else '',err if err is not None else '',int(err is not None and err<=.5),abs(r[0]-t)/NS,abs(target[0]-t)/NS))
    if total<20: raise ValueError('Insufficient truth-matched scans; check sensor stamps')
    out=Path(a.out); out.mkdir(parents=True,exist_ok=False)
    csv_write(out/'tracks.csv',['scan_sim_ns','track_id','x_lidar_m','y_lidar_m','vx_mps','vy_mps','beam_count'],tracks)
    csv_write(out/'evaluation.csv',['scan_sim_ns','truth_x_lidar_m','truth_y_lidar_m','track_id','estimate_x_m','estimate_y_m','error_m','within_0_5m','robot_time_offset_s','actor_time_offset_s'],eval_rows)
    csv_write(out/'background.csv',['beam','median_range_m'],enumerate(bg))
    report={'test':'stationary single-actor LiDAR foreground tracking','calibration_scans':ncal,'empty_holdout_scans':len(holdout),'empty_holdout_track_samples':negatives,'empty_holdout_false_detection_fraction':negatives/len(holdout),'actor_scans':len(s),'truth_matched_scans':total,'unmatched_truth_scans':no_truth,'track_output_samples_with_truth':detected,'track_output_fraction':detected/total,'within_0_5m_samples':matched,'within_0_5m_fraction_all_evaluated_scans':matched/total,'mean_centroid_error_m':sum(errors)/len(errors) if errors else None,'rmse_centroid_m':math.sqrt(sum(e*e for e in errors)/len(errors)) if errors else None,'track_ids_created':tracker.id,'stationary_max_world_drift_m':drift,'stationary_max_yaw_drift_rad':yawdrift,'truth_match_tolerance_s':.12,'lidar_mount_x_m':MOUNT_X,'limitations':['Single scripted actor in a stationary known scene; no semantic person classification, no moving-platform compensation or multi-object tracking.','LiDAR return centroid compared to actor root, not anatomical center; occlusion and rendering latency not modeled.','Ground truth used only for scoring and stationary check; no truth used for foreground extraction or track association.','0.5 m is an experimental evaluation gate; samples are correlated, not independent trials.','No live navigation integration; no physical safety claim.']}
    (out/'metrics.json').write_text(json.dumps(report,indent=2)+'\n');print(json.dumps(report,indent=2))

def self_test():
    n=360; inc=2*math.pi/(n-1); amin=-math.pi
    def scan(t,ranges): return (t,amin,inc,ranges,.12,12.)
    base=[scan(i*100_000_000,[8.]*n) for i in range(40)]
    bg=background(base); assert not clusters(base[-1],bg)
    ranges=[8.]*n
    for i in (178,179,180,181): ranges[i]=2.
    cs=clusters(scan(5*NS,ranges),bg); assert len(cs)==1 and abs(cs[0][0]-2)<.01
    tr=Tracker(); assert tr.update(5*NS,cs)[0]==1
    assert tr.update(5*NS+100_000_000,[(2.1,0.,4)])[0]==1
    assert tr.update(5*NS+200_000_000,[]) is None
    assert tr.update(6*NS,cs)[0]==2
    assert lidar_truth((0,0.,0.,0.),(0,2.15,0.))==(2.,0.)
    assert nearest([(0,0),(NS,1)],NS+100_000_000)==(NS,1)
    assert nearest([(0,0),(NS,1)],NS//2) is None
    print('PASS: synthetic foreground, association, dropout and evaluation transform tests (not Gazebo evidence)')

if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__); p.add_argument('--self-test',action='store_true');p.add_argument('--background');p.add_argument('--actor');p.add_argument('--out');a=p.parse_args()
    if a.self_test:self_test()
    elif not all((a.background,a.actor,a.out)):p.error('Specify --background, --actor and --out')
    else:run(a)

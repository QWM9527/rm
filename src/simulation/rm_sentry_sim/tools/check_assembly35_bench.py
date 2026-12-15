#!/usr/bin/env python3
"""Measure diagnostic gimbal bench joint and loop geometry; not acceptance tests.

Set GZ_PARTITION for the isolated running bench before invoking. Sends 0.1 and
0.2 rad test commands, then zero. Never use this tool with a real robot.
"""
import argparse
import json
import math
import time
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
from gz.transport13 import Node
from gz.msgs10.model_pb2 import Model
from gz.msgs10.pose_v_pb2 import Pose_V
from gz.msgs10.double_pb2 import Double

p=argparse.ArgumentParser(description=__doc__);p.add_argument('--seconds',type=float,default=12.);p.add_argument('--output',type=Path);p.add_argument('--world',default='stage35_gimbal_tree');p.add_argument('--targets',default='0.1,0.2');p.add_argument('--coupled-head',action='store_true');a=p.parse_args()
if not math.isfinite(a.seconds) or a.seconds<2:raise ValueError('seconds must be at least 2')
targets=[float(x) for x in a.targets.split(',')]
if not targets or not all(math.isfinite(x) and 0<=x<=math.pi/6 for x in targets):raise ValueError('targets must be between 0 and pi/6 radians')
spec=json.loads((Path(__file__).resolve().parents[1]/'assembly35/gimbal_bench_report.json').read_text())['joints']
refs=[j for j in spec if j['name'] in ('ArmBase','ArmUWB','GasSlide','GasArm')]
node=Node();pub=node.advertise('/test/fold',Double);head_pub=node.advertise('/test/head',Double) if a.coupled_head else None;rows=[];values=[];last=[0.];invalid=[0]; start=time.monotonic()
def joint_cb(msg):
 now=time.monotonic()
 if now-last[0]<.02:return
 last[0]=now;row={j.name:j.axis1.position for j in msg.joint};row['_vel']={j.name:j.axis1.velocity for j in msg.joint};row['_time']=now-start;rows.append(row)
def pose_cb(msg):
 data={v.name:v for v in msg.pose}
 for j in refs:
  if j['parent'] not in data or j['child'] not in data:continue
  points=[];rotations=[]
  for name,key in ((j['parent'],'parent_anchor_local_m'),(j['child'],'child_anchor_local_m')):
   v=data[name];q=v.orientation;xyz=np.array([v.position.x,v.position.y,v.position.z]);qv=np.array([q.x,q.y,q.z,q.w])
   if not np.isfinite(xyz).all() or not np.isfinite(qv).all() or np.linalg.norm(qv)<1e-9:invalid[0]+=1;return
   rot=Rotation.from_quat(qv);points.append(rot.apply(j[key])+xyz);rotations.append(rot)
  delta=points[1]-points[0]
  if j['name']=='GasSlide':
   axis0=rotations[0].apply(j['parent_axis_local']);axis1=rotations[1].apply(j['child_axis_local']);along=float(delta@axis0)
   err=float(np.linalg.norm(delta-along*axis0));angle=math.degrees(math.acos(np.clip(axis0@axis1,-1,1)))
  else:err=float(np.linalg.norm(delta));along=0.;angle=0.
  values.append((j['name'],err,along,angle,time.monotonic()-start))
node.subscribe(Model,f'/world/{a.world}/model/stage35_gimbal/joint_state',joint_cb)
node.subscribe(Pose_V,f'/world/{a.world}/pose/info',pose_cb)
start=time.monotonic()
while time.monotonic()-start<a.seconds:
 msg=Double();msg.data=targets[min(int((time.monotonic()-start)/a.seconds*len(targets)),len(targets)-1)];pub.publish(msg)
 if head_pub is not None and rows and 'FoldDrive' in rows[-1]:
  head=Double();head.data=-rows[-1]['FoldDrive'];head_pub.publish(head)
 time.sleep(.1)
msg=Double();msg.data=0;pub.publish(msg)
node.unsubscribe(f'/world/{a.world}/model/stage35_gimbal/joint_state')
node.unsubscribe(f'/world/{a.world}/pose/info')
time.sleep(.2)
result={'joint_samples':len(rows),'geometry_samples':len(values),'invalid_pose_samples':invalid[0], 'joints':{},'geometry':{}}
for name in ('FoldDrive','CrankCoupler','CouplerArm','CrankUWB','HeadPitch','GasSlide','Yaw2Output'):
 v=[r[name] for r in rows if name in r]
 if v:
  velocity=[r['_vel'][name] for r in rows if name in r['_vel']]
  steady=[r['_vel'][name] for r in rows if r['_time']>=a.seconds-2 and name in r['_vel']]
  result['joints'][name]={'min':min(v),'max':max(v),'last':v[-1],'finite':all(math.isfinite(x) for x in v+velocity), 'peak_abs_velocity':max(map(abs,velocity)),'last_two_seconds_rms_velocity':math.sqrt(sum(x*x for x in steady)/len(steady)) if steady else None} 
for name in ('ArmBase','ArmUWB','GasSlide','GasArm'):
 v=[r for r in values if r[0]==name]
 if v:result['geometry'][name]={'max_perpendicular_mm':max(r[1] for r in v)*1000,'final_perpendicular_mm':v[-1][1]*1000,'final_axial_mm':v[-1][2]*1000,'max_axis_angle_deg':max(r[3] for r in v)}
result['segments']=[]
for i,target in enumerate(targets):
 end=(i+1)*a.seconds/len(targets);begin=max(i*a.seconds/len(targets),end-1.0)
 sample=[r['FoldDrive'] for r in rows if begin<=r['_time']<=end and 'FoldDrive' in r]
 if sample:result['segments'].append({'target_rad':target,'last_rad':sample[-1],'mean_rad':sum(sample)/len(sample),'max_error_rad_last_second':max(abs(x-target) for x in sample),'samples':len(sample)})
print(json.dumps(result,indent=2))
if a.output:a.output.write_text(json.dumps(result,indent=2)+'\n')
if not rows or not values or invalid[0]:raise SystemExit('Missing or nonfinite telemetry')

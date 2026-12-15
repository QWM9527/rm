#!/usr/bin/env python3
"""Rate-limited ideal geometry for a visual-only Gazebo gimbal."""
import importlib.util
import json
import math
import os
import time
import signal
import threading
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
from ament_index_python.packages import get_package_share_directory
from gz.transport13 import Node
from gz.msgs10.pose_v_pb2 import Pose_V
from gz.msgs10.vector3d_pb2 import Vector3d

share=Path(get_package_share_directory('rm_sentry_sim'))
spec=importlib.util.spec_from_file_location('gimbal_kinematics',share/'tools/gimbal_kinematics.py')
module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
solver=module.GimbalKinematics(share/'gimbal_preview/gimbal_kinematics.json')
groups=json.loads((share/'gimbal_preview/parts_manifest.json').read_text())['groups']
node=Node(); publisher=node.advertise('/sim/gimbal_visual_poses',Pose_V)
state_publisher=node.advertise('/sim/gimbal_state_deg',Vector3d)
lock=threading.Lock(); target=np.zeros(3); current=np.zeros(3); previous=time.monotonic()
mount_z=float(os.environ.get("RM_GIMBAL_MOUNT_Z", "0"))
if not math.isfinite(mount_z): raise ValueError("Invalid mount height")
assembly35=os.environ.get('RM_GIMBAL_ASSEMBLY35')=='1'
mount=np.eye(4)
if assembly35:
    mount=np.asarray(json.loads((share/'assembly35/manifest.json').read_text())['gimbal_to_chassis_matrix'],dtype=float)
    if mount.shape!=(4,4) or not np.isfinite(mount).all(): raise ValueError('Invalid stage-35 mount matrix')
mount[2,3]+=mount_z

def command(msg):
    global target
    values=np.array([msg.x,msg.y,msg.z])
    if np.isfinite(values).all() and -5<=values[0]<=5 and 0<=values[1]<=30 and -5<=values[2]<=5:
        with lock: target=values
    else: print('Rejected gimbal target: yaw ±5, fold 0–30, beta ±5 degrees',flush=True)

def update():
    global previous,current
    t=time.monotonic()
    with lock:
        dt=t-previous
        if dt<0.05: return
        previous=t
        delta=target-current
        # Maintain the linkage exactly while respecting each axis' speed limit.
        rates=np.array([10.,10.,10.]); ratio=max(1.,float(np.max(np.abs(delta)/(rates*min(dt,0.2)))))
        current=current+delta/ratio
        angles=current.copy()
    transforms=solver.solve(*angles); out=Pose_V()
    for index,item in enumerate(groups):
        if assembly35 and item['body']=='G04': continue
        h=mount @ transforms[item['body']]; q=Rotation.from_matrix(h[:3,:3]).as_quat(); p=out.pose.add()
        p.name=f'animated_gimbal_{index}'; p.position.x=h[0,3];p.position.y=h[1,3];p.position.z=h[2,3]
        p.orientation.x=q[0];p.orientation.y=q[1];p.orientation.z=q[2];p.orientation.w=q[3]
    publisher.publish(out)
    status=Vector3d();status.x,status.y,status.z=map(float,angles);state_publisher.publish(status)

node.subscribe(Vector3d,'/sim/gimbal_pose_deg',command)
print('Visual-only gimbal controller ready: /sim/gimbal_pose_deg (yaw, fold, beta in degrees)',flush=True)
try:
    while True:
        time.sleep(0.05)
        update()
except KeyboardInterrupt: pass
finally:
    signal.signal(signal.SIGINT, signal.SIG_IGN)
    node.unsubscribe('/sim/gimbal_pose_deg')
    time.sleep(0.2)


#!/usr/bin/env python3
"""Experiment-only stage-35 simulated gimbal target and feedback adapter.

This controls Gazebo joint position plugins, not any physical robot. Source
mass/motor values are provisional and the missing hinge uses soft constraints.
"""
import math
import os
import threading
import time
import signal
import numpy as np
from gz.transport13 import Node
from gz.msgs10.clock_pb2 import Clock
from gz.msgs10.model_pb2 import Model
from gz.msgs10.vector3d_pb2 import Vector3d
from gz.msgs10.double_pb2 import Double

fold_limit = float(os.environ.get('RM_SIM_FOLD_LIMIT_DEG', '30'))
fold_rate = float(os.environ.get('RM_SIM_FOLD_RATE_DEG_S', '1'))
if not math.isfinite(fold_rate) or not 1 <= fold_rate <= 2:
    raise ValueError('RM_SIM_FOLD_RATE_DEG_S must be between 1 and 2')
if not math.isfinite(fold_limit) or not 30 <= fold_limit <= 80:
    raise ValueError('RM_SIM_FOLD_LIMIT_DEG must be between 30 and 80')
node=Node();lock=threading.Lock()
pubs={name:node.advertise('/sim/gimbal_actuator/'+name,Double) for name in ('yaw','fold','head')}
status_pub=node.advertise('/sim/gimbal_state_deg',Vector3d)
target=np.zeros(3);ramp=None;actual=None;previous=None;last_publish_wall=0.


def on_command(msg):
    global target
    values=np.array([msg.x,msg.y,msg.z],dtype=float)
    if np.isfinite(values).all() and -5<=values[0]<=5 and 0<=values[1]<=fold_limit and -5<=values[2]<=5:
        with lock:target=values
    else: print(f'Rejected gimbal target: yaw ±5, fold 0–{fold_limit:g}, beta ±5 degrees',flush=True)


def on_joint(msg):
    global actual
    positions={j.name:j.axis1.position for j in msg.joint}
    if not all(x in positions for x in ('Yaw2Output','FoldDrive','HeadPitch')):return
    values=np.degrees([positions['Yaw2Output'],positions['FoldDrive'],positions['FoldDrive']+positions['HeadPitch']])
    if not np.isfinite(values).all():return
    stamp=msg.header.stamp.sec+msg.header.stamp.nsec*1e-9
    with lock:
        # A queued pre-reset joint sample must not seed the new epoch.
        if previous is not None and stamp>previous+.5:return
        actual=values


def on_clock(msg):
    global previous,ramp,last_publish_wall,target,actual
    sim=msg.sim.sec+msg.sim.nsec*1e-9
    with lock:
        if actual is None:return
        if previous is not None and sim<previous-.5:
            # Reset drops the previous target and waits for fresh feedback;
            # never replay a pre-reset motion into the restarted simulation.
            previous=sim;target=np.zeros(3);actual=None;ramp=None
            print('Simulation clock rewound; cleared gimbal target',flush=True)
            return
        if previous is None:
            previous=sim
            ramp=np.clip(actual,[-5,0,-5],[5,fold_limit,5])
            return
        if sim<previous:
            return
        if ramp is None:
            ramp=np.clip(actual,[-5,0,-5],[5,fold_limit,5])
        dt=sim-previous
        if dt<.02:return
        previous=sim
        # Limits are based on simulated time, so slowing physics does not
        # silently increase speed or force in the physical model.
        dt=min(dt,.1);rates=np.array([1.,fold_rate,.5]);delta=target-ramp
        ratio=max(1.,float(np.max(np.abs(delta)/(rates*dt))))
        ramp=ramp+delta/ratio
        # Elevation beta is measured relative to chassis; head joint angle is
        # beta minus measured fold, within the documented software range.
        desired={'yaw':math.radians(float(ramp[0])), 'fold':math.radians(float(ramp[1])),
                 'head':math.radians(float(np.clip(ramp[2]-actual[1],-fold_limit-5,5)))}
        measured=actual.copy()
    for name,value in desired.items():
        message=Double();message.data=value;pubs[name].publish(message)
    now=time.monotonic()
    if now-last_publish_wall>.1:
        message=Vector3d();message.x,message.y,message.z=map(float,measured);status_pub.publish(message);last_publish_wall=now


node.subscribe(Vector3d,'/sim/gimbal_pose_deg',on_command)
node.subscribe(Model,'/world/rmul2027_assembled_physical/model/sentry_four_wheel/joint_state',on_joint)
node.subscribe(Clock,'/clock',on_clock)
print('Experimental simulated dynamic gimbal adapter started; waiting for clock and joint feedback',flush=True)
try:threading.Event().wait()
except KeyboardInterrupt:pass
finally:
    signal.signal(signal.SIGINT, signal.SIG_IGN)
    node.unsubscribe('/sim/gimbal_pose_deg')
    node.unsubscribe('/world/rmul2027_assembled_physical/model/sentry_four_wheel/joint_state')
    node.unsubscribe('/clock')
    time.sleep(0.2)


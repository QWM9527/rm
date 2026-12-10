"""Operator-marked slow-motion observation; no actuator topics or formal TF."""
import json
import math
from pathlib import Path
import shutil
import time
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile,ReliabilityPolicy
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu,PointCloud2

def main():
    root=Path('/artifacts');rclpy.init();node=Node('pointlio_motion_watchdog')
    start=time.monotonic();phase='WARMUP';entered=start;poses=[];streams={k:[] for k in ('odom','imu','cloud')};errors=[];anchor=None
    qos=QoSProfile(depth=200,reliability=ReliabilityPolicy.BEST_EFFORT)
    def track(name,m):
        now=time.monotonic();stamp=m.header.stamp.sec*1000000000+m.header.stamp.nanosec
        if streams[name] and stamp<=streams[name][-1][1]:errors.append(name+' timestamp did not increase')
        streams[name].append((now,stamp))
    def odom(m):
        track('odom',m);p=m.pose.pose.position;q=m.pose.pose.orientation
        pos=(p.x,p.y,p.z);quat=(q.x,q.y,q.z,q.w)
        if not all(math.isfinite(x) for x in pos+quat) or max(map(abs,pos))>50:errors.append('invalid/huge odometry');return
        if poses and math.dist(pos,poses[-1][2])>.5:errors.append('odometry jump >0.5m')
        poses.append((time.monotonic()-start,phase,pos,quat))
    def cloud(m):
        track('cloud',m)
        if not m.width*m.height:errors.append('empty registered cloud')
    node.create_subscription(Odometry,'/aft_mapped_to_init',odom,qos)
    node.create_subscription(Imu,'/livox/imu',lambda m:track('imu',m),qos)
    node.create_subscription(PointCloud2,'/cloud_registered',cloud,qos)
    def status():
        d={'phase':phase,'elapsed_s':round(time.monotonic()-start,1),'counts':{k:len(v) for k,v in streams.items()},'last_position':poses[-1][2] if poses else None,'errors':errors}
        temp=root/'status.tmp';temp.write_text(json.dumps(d));temp.replace(root/'status.json')
    try:
        while phase!='COMPLETE' and not errors:
            rclpy.spin_once(node,timeout_sec=.05);now=time.monotonic()
            if shutil.disk_usage(root).free<4*1024**3:errors.append('less than 4GiB free')
            if now-start>300:errors.append('overall timeout')
            if now-start>30 and any(not v for v in streams.values()):errors.append('missing input/output stream')
            for name,values in streams.items():
                if values and now-values[-1][0]>1:errors.append(name+' stale >1s')
            if phase=='WARMUP':
                stable=len(poses)>=50 and all(v and now-v[-1][0]<.5 for v in streams.values()) and max(math.dist(p[2],poses[-1][2]) for p in poses[-30:])<.10
                if now-start>=15 and stable:
                    phase='READY';entered=now;anchor=poses[-1]
                elif now-start>30:errors.append('initialization/stationary gate not ready')
            elif phase=='READY':
                if (root/'start-motion').exists():phase='MOVE';entered=now;anchor=poses[-1]
                elif now-entered>120:errors.append('operator start timeout')
            elif phase=='MOVE':
                if (root/'finish-motion').exists():phase='SETTLE';entered=now
                elif now-entered>120:errors.append('motion phase exceeded 120s; completion not confirmed')
            elif phase=='SETTLE' and now-entered>=10:phase='COMPLETE'
            status()
        moved=[p for p in poses if p[1] in ('MOVE','SETTLE')]
        excursion=max((math.dist(p[2],anchor[2]) for p in moved),default=0.) if anchor else 0.
        if phase=='COMPLETE' and excursion<.3:errors.append('insufficient estimated motion for moving validation')
        final=[p for p in poses if p[1]=='SETTLE']
        settling=max((math.dist(p[2],final[0][2]) for p in final),default=None)
        closure=math.dist(poses[-1][2],anchor[2]) if anchor and poses else None
        result={'test':'operator-marked slow-motion bench observation','phase':phase,'duration_s':round(time.monotonic()-start,2),'counts':{k:len(v) for k,v in streams.items()},'max_estimated_excursion_m':excursion,'estimated_return_offset_m':closure,'settle_position_excursion_m':settling,'operator_finished':(root/'finish-motion').exists(),'errors':sorted(set(errors)),'passed':phase=='COMPLETE' and not errors,'not_established':['absolute accuracy','true return-to-origin error','long-term stability','map localization','chassis calibration']}
        (root/'result.json').write_text(json.dumps(result,indent=2));(root/'trajectory.json').write_text(json.dumps(poses));status();print(json.dumps(result,indent=2),flush=True)
        if not result['passed']:raise SystemExit(1)
    finally:node.destroy_node();rclpy.shutdown()
if __name__=='__main__':main()

"""Static bench watchdog, no robot frame or map localization claims."""
import json
import math
import time
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from nav_msgs.msg import Odometry
from sensor_msgs.msg import PointCloud2,Imu


def main():
    rclpy.init();node=Node('pointlio_static_check');start=time.monotonic()
    streams={name:[] for name in ('odom','cloud','imu')};poses=[];errors=[];last_pose=None
    qos=QoSProfile(depth=200,reliability=ReliabilityPolicy.BEST_EFFORT)
    def track(name,m):
        now=time.monotonic();stamp=m.header.stamp.sec+m.header.stamp.nanosec*1e-9
        streams[name].append((now,stamp))
    def odom(m):
        nonlocal last_pose
        track('odom',m);p=m.pose.pose.position;q=m.pose.pose.orientation
        position=(p.x,p.y,p.z);quat=(q.x,q.y,q.z,q.w)
        if not all(math.isfinite(v) for v in position+quat):errors.append('nonfinite odometry');return
        if max(map(abs,position))>50:errors.append('absolute coordinate exceeds bench limit');return
        if last_pose and math.dist(position,last_pose)>1:errors.append('odometry jump exceeds 1m');return
        last_pose=position
        if time.monotonic()-start>=15:poses.append((time.monotonic()-start,position,quat))
    node.create_subscription(Odometry,'/aft_mapped_to_init',odom,qos)
    def cloud(m):
        track('cloud',m)
        if m.width*m.height==0:errors.append('empty registered cloud')
    node.create_subscription(PointCloud2,'/cloud_registered',cloud,qos)
    node.create_subscription(Imu,'/livox/imu',lambda m:track('imu',m),qos)
    try:
        print('STATIC_SAMPLE_STARTED: keep sensor stationary; 15s warmup + 60s observation',flush=True)
        while time.monotonic()-start<75 and not errors:
            rclpy.spin_once(node,timeout_sec=.05)
            if time.monotonic()-start>30 and not streams['odom']:errors.append('no odometry within 30s')
            if streams['odom'] and time.monotonic()-streams['odom'][-1][0]>2:errors.append('odometry stale >2s')
        now=time.monotonic();stats={}
        for name,values in streams.items():
            hz=(len(values)-1)/(values[-1][0]-values[0][0]) if len(values)>1 else 0
            monotonic=all(b[1]>a[1] for a,b in zip(values,values[1:]))
            stats[name]={'messages':len(values),'rate_hz':round(hz,2),'timestamps_strictly_increasing':monotonic}
            if hz<(150 if name=='imu' else 5) or not monotonic:errors.append(name+' stream below threshold or invalid timestamps')
            if not values or now-values[-1][0]>1:errors.append(name+' stale at completion')
        drift=angle=None
        if len(poses)>10:
            origin=poses[0][1];q0=poses[0][2];norm=lambda q:math.sqrt(sum(v*v for v in q))
            drift=max(math.dist(p,origin) for _,p,q in poses)
            angle=max(math.degrees(2*math.acos(min(1.,abs(sum(a*b for a,b in zip(q0,q)))/max(norm(q0)*norm(q),1e-9)))) for _,p,q in poses)
            if drift>.2:errors.append('static position excursion >0.2m')
            if angle>5:errors.append('static orientation excursion >5deg')
        else:errors.append('insufficient post-warmup poses')
        report={'test':'Point-LIO static bench, 15s warmup + 60s observation','duration_s':round(now-start,2),'streams':stats,'post_warmup_samples':len(poses),'max_relative_excursion_m':drift,'max_relative_rotation_deg':angle,'frame':'camera_init / aft_mapped; not robot TF','errors':sorted(set(errors)),'passed':not errors,'not_established':['long-term stability','motion accuracy','map localization','chassis extrinsics']}
        print(json.dumps(report,indent=2),flush=True)
        with open('/artifacts/pointlio-static-result.json','w') as f:json.dump(report,f,indent=2)
        with open('/artifacts/pointlio-static-trajectory.json','w') as f:json.dump(poses,f)
        if errors:raise SystemExit(1)
    finally:node.destroy_node();rclpy.shutdown()
if __name__=='__main__':main()

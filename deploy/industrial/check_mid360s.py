"""Observe real raw data; no navigation, actuation or frame transforms."""
import json
import math
import time
import statistics
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data, QoSProfile, ReliabilityPolicy
from livox_ros_driver2.msg import CustomMsg
from sensor_msgs.msg import Imu

def main():
    rclpy.init();node=Node('mid360s_raw_check')
    data={'lidar':[],'imu':[]};bad=[];sample={}
    def stamp(msg):return msg.header.stamp.sec+msg.header.stamp.nanosec*1e-9
    def lidar(msg):
        data['lidar'].append((time.monotonic(),stamp(msg)))
        if msg.point_num<=0 or msg.point_num!=len(msg.points):bad.append('empty/mismatched point count')
        if any(not all(math.isfinite(v) for v in (p.x,p.y,p.z)) for p in msg.points):bad.append('nonfinite point')
        sample['points_per_message']=msg.point_num;sample['lidar_frame']=msg.header.frame_id;sample['timebase']=msg.timebase
    def imu(msg):
        data['imu'].append((time.monotonic(),stamp(msg)))
        a=msg.linear_acceleration;w=msg.angular_velocity
        if not all(math.isfinite(v) for v in (a.x,a.y,a.z,w.x,w.y,w.z)):bad.append('nonfinite IMU')
        sample['acceleration_norm']=math.sqrt(a.x*a.x+a.y*a.y+a.z*a.z);sample['imu_frame']=msg.header.frame_id
    node.create_subscription(CustomMsg,'/livox/lidar',lidar,qos_profile_sensor_data)
    node.create_subscription(Imu,'/livox/imu',imu,QoSProfile(depth=200,reliability=ReliabilityPolicy.BEST_EFFORT))
    try:
        end=time.monotonic()+20
        while time.monotonic()<end:rclpy.spin_once(node,timeout_sec=.1)
        result={}
        for key,values in data.items():
            rate=(len(values)-1)/(values[-1][0]-values[0][0]) if len(values)>1 else 0.
            monotonic=all(b[1]>a[1] for a,b in zip(values,values[1:]))
            intervals=[b[1]-a[1] for a,b in zip(values,values[1:])]
            result[key]={'messages':len(values),'rate_hz':round(rate,2),'timestamps_strictly_increasing':monotonic,'median_stamp_interval_ms':round(statistics.median(intervals)*1000,3) if intervals else None,'max_stamp_interval_ms':round(max(intervals)*1000,3) if intervals else None}
            if len(values)<10 or rate<(5 if key=='lidar' else 50) or not monotonic:bad.append(key+' stream invalid or below check threshold')
        result.update(sample=sample,errors=sorted(set(bad)),passed=not bad)
        print(json.dumps(result,indent=2),flush=True)
        if bad:raise SystemExit(1)
    finally:node.destroy_node();rclpy.shutdown()
if __name__=='__main__':main()

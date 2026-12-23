#!/usr/bin/env python3
"""Gazebo truth localization for planner/controller demonstrations only."""
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy._rclpy_pybind11 import RCLError
from rclpy.qos import qos_profile_sensor_data
from nav_msgs.msg import Odometry
from sensor_msgs.msg import PointCloud2,PointField
from sensor_msgs_py import point_cloud2
from geometry_msgs.msg import TransformStamped
from tf2_ros import TransformBroadcaster,StaticTransformBroadcaster
from scipy.spatial.transform import Rotation
from copy import deepcopy

class Localization(Node):
    def __init__(self):
        super().__init__('algorithm_truth_localization');self.pose=None
        self.tf=TransformBroadcaster(self);self.static=StaticTransformBroadcaster(self)
        t=TransformStamped();t.header.frame_id='sim_lio_map';t.child_frame_id='sim_lio_odom';t.transform.rotation.w=1.;self.static.sendTransform(t)
        self.odom=self.create_publisher(Odometry,'/aft_mapped_to_init',10)
        self.cloud=self.create_publisher(PointCloud2,'/cloud_registered',10)
        self.create_subscription(Odometry,'/sim/ground_truth/odom',self.receive,qos_profile_sensor_data)
        self.create_subscription(PointCloud2,'/sim/lidar3d/points',self.scan,qos_profile_sensor_data)
        self.get_logger().warning('Gazebo truth pose: evaluating navigation, not LIO/GICP')
    def receive(self,m):
        self.pose=deepcopy(m)
        q=m.pose.pose.orientation;r=Rotation.from_quat([q.x,q.y,q.z,q.w]);p=m.pose.pose.position
        xyz=np.array([p.x,p.y,p.z])+r.apply([0,0,.2])
        o=deepcopy(m);o.header.frame_id='camera_init';o.child_frame_id='body'
        o.pose.pose.position.x,o.pose.pose.position.y,o.pose.pose.position.z=map(float,xyz)
        self.odom.publish(o)
        t=TransformStamped();t.header=m.header;t.header.frame_id='sim_lio_odom';t.child_frame_id='sim_lio_imu'
        t.transform.translation.x,t.transform.translation.y,t.transform.translation.z=map(float,xyz);t.transform.rotation=q;self.tf.sendTransform(t)
    def scan(self,m):
        if self.pose is None:return
        o=self.pose;dt=(m.header.stamp.sec-o.header.stamp.sec)+(m.header.stamp.nanosec-o.header.stamp.nanosec)*1e-9
        if abs(dt)>.15:return
        p=o.pose.pose.position;q=o.pose.pose.orientation
        r=Rotation.from_quat([q.x,q.y,q.z,q.w])
        pts=point_cloud2.read_points_numpy(m,field_names=('x','y','z'),skip_nans=True)
        pts=r.apply(pts+[.05575972,-.16627114,.15428337])+[p.x,p.y,p.z]
        h=deepcopy(m.header);h.frame_id='camera_init';fields=[PointField(name=name,offset=i*4,datatype=PointField.FLOAT32,count=1) for i,name in enumerate(('x','y','z','intensity'))]
        data=np.column_stack([pts,np.ones(len(pts))]).astype(np.float32)
        self.cloud.publish(point_cloud2.create_cloud(h,fields,data))

def main():
    rclpy.init();n=Localization()
    try:rclpy.spin(n)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):pass
    except RCLError:
        if rclpy.ok():
            raise
    finally:n.destroy_node();rclpy.try_shutdown()
if __name__=='__main__':main()

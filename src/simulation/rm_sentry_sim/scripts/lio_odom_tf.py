#!/usr/bin/env python3
"""Publish simulation Point-LIO IMU pose as an isolated odometry TF chain."""
import math
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from nav_msgs.msg import Odometry
from geometry_msgs.msg import TransformStamped
from tf2_ros import TransformBroadcaster

class LioOdomTf(Node):
    def __init__(self):
        super().__init__('sim_lio_odom_tf')
        self.tf=TransformBroadcaster(self)
        self.create_subscription(Odometry,'/aft_mapped_to_init',self.on_odom,qos_profile_sensor_data)

    def on_odom(self,msg):
        if msg.header.frame_id!='camera_init' or msg.child_frame_id!='body':
            self.get_logger().warning('Ignoring unexpected Point-LIO frames',throttle_duration_sec=10.0);return
        p=msg.pose.pose.position;q=msg.pose.pose.orientation
        if not all(math.isfinite(v) for v in (p.x,p.y,p.z,q.x,q.y,q.z,q.w)) or abs(q.x*q.x+q.y*q.y+q.z*q.z+q.w*q.w-1)>0.05:
            return
        t=TransformStamped();t.header=msg.header;t.header.frame_id='sim_lio_odom';t.child_frame_id='sim_lio_imu'
        t.transform.translation.x=p.x;t.transform.translation.y=p.y;t.transform.translation.z=p.z;t.transform.rotation=q
        self.tf.sendTransform(t)

def main():
    rclpy.init();node=LioOdomTf()
    try:rclpy.spin(node)
    except KeyboardInterrupt:pass
    finally:node.destroy_node();rclpy.try_shutdown()

if __name__=='__main__':main()

#!/usr/bin/env python3
"""Produce finite simulation velocity odometry, deriving yaw rate from pose."""
import math
import rclpy
from rclpy.node import Node
from rclpy._rclpy_pybind11 import RCLError
from rclpy.qos import qos_profile_sensor_data
from nav_msgs.msg import Odometry

class VelocityOdom(Node):
    def __init__(self):
        super().__init__('sim_velocity_odom');self.last=None
        # SafetySupervisor and Nav2 subscribe reliably; reliable publishers also
        # match best-effort subscribers used by the simulation probes.
        self.pub=self.create_publisher(Odometry,'/sim/nav_odom',10)
        self.create_subscription(Odometry,'/sim/ground_truth/odom',self.receive,qos_profile_sensor_data)
        self.get_logger().warning('Simulation-only velocity feedback; yaw rate derived from Gazebo orientation')
    def receive(self,msg):
        p=msg.pose.pose.position;q=msg.pose.pose.orientation;v=msg.twist.twist.linear
        if not all(math.isfinite(x) for x in (p.x,p.y,p.z,q.x,q.y,q.z,q.w,v.x,v.y)):
            self.last=None;self.get_logger().warning('Invalid simulation pose or linear velocity',throttle_duration_sec=5.0);return
        if not .95 <= q.x*q.x+q.y*q.y+q.z*q.z+q.w*q.w <= 1.05 or abs(v.x)>3 or abs(v.y)>3:
            self.last=None;return
        t=msg.header.stamp.sec+msg.header.stamp.nanosec*1e-9
        yaw=math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
        old=self.last;self.last=(t,yaw)
        if old is None:return
        dt=t-old[0]
        if dt<=0.001 or dt>1.0:return
        delta=math.atan2(math.sin(yaw-old[1]),math.cos(yaw-old[1]));rate=delta/dt
        if not math.isfinite(rate) or abs(rate)>3.0:
            self.get_logger().warning('Invalid derived simulation yaw rate',throttle_duration_sec=5.0);return
        msg.twist.twist.linear.z=0.0
        msg.twist.twist.angular.x=0.0;msg.twist.twist.angular.y=0.0;msg.twist.twist.angular.z=rate
        self.pub.publish(msg)

def main():
    rclpy.init();n=VelocityOdom()
    try:rclpy.spin(n)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):pass
    except RCLError:
        if rclpy.ok():
            raise
    finally:n.destroy_node();rclpy.try_shutdown()
if __name__=='__main__':main()

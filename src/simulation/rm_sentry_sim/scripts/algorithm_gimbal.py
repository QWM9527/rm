#!/usr/bin/env python3
"""Instant logical gimbal state for navigation algorithm tests only."""
import math
import rclpy
from rclpy.node import Node
from rclpy._rclpy_pybind11 import RCLError
from geometry_msgs.msg import Vector3

class Gimbal(Node):
    def __init__(self):
        super().__init__('algorithm_gimbal')
        self.state=Vector3()
        self.pub=self.create_publisher(Vector3,'/sim/gimbal_state_deg',10)
        self.create_subscription(Vector3,'/sim/gimbal_pose_deg',self.receive,10)
        self.create_timer(.05,lambda:self.pub.publish(self.state))
    def receive(self,msg):
        if all(math.isfinite(v) for v in (msg.x,msg.y,msg.z)) and 0<=msg.y<=80 and abs(msg.x)<=5 and abs(msg.z)<=5:self.state=msg

def main():
    rclpy.init();n=Gimbal()
    try:rclpy.spin(n)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):pass
    except RCLError:
        if rclpy.ok():
            raise
    finally:n.destroy_node();rclpy.try_shutdown()
if __name__=='__main__':main()

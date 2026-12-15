#!/usr/bin/env python3
"""Publish a saved sim truth-assisted XYZ PCD for RViz display only."""
from pathlib import Path
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile,DurabilityPolicy,ReliabilityPolicy
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Header

class PriorMap(Node):
    def __init__(self):
        super().__init__('sim_prior_map_display')
        self.declare_parameter('pcd','');self.declare_parameter('hide_floor',True)
        raw=Path(self.get_parameter('pcd').value).expanduser().read_bytes()
        header,data=raw.split(b'DATA binary\n',1)
        if b'frame: sim_odom' not in header or b'FIELDS x y z\n' not in header or len(data)%12:
            raise ValueError('Expected a sim_odom truth-assisted binary XYZ PCD')
        pts=np.frombuffer(data,dtype='<f4').reshape(-1,3);pts=pts[np.isfinite(pts).all(axis=1)]
        if self.get_parameter('hide_floor').value:pts=pts[(pts[:,2]<-.06)|(pts[:,2]>.06)]
        h=Header();h.frame_id='sim_lio_map';self.cloud=point_cloud2.create_cloud_xyz32(h,pts)
        qos=QoSProfile(depth=1,reliability=ReliabilityPolicy.RELIABLE,durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.pub=self.create_publisher(type(self.cloud),'/sim/prior_map_display',qos)
        self.create_timer(3.0,self.publish);self.get_logger().info(f'Display-only prior map: {len(pts)} points')
    def publish(self):self.cloud.header.stamp=self.get_clock().now().to_msg();self.pub.publish(self.cloud)

def main():
    rclpy.init();n=PriorMap()
    try:rclpy.spin(n)
    except KeyboardInterrupt:pass
    finally:n.destroy_node();rclpy.try_shutdown()
if __name__=='__main__':main()

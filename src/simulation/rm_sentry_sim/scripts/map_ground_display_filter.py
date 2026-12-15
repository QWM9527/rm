#!/usr/bin/env python3
"""Hide the dominant horizontal floor band in the RViz view, never in the PCD."""
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2

class GroundDisplayFilter(Node):
    def __init__(self):
        super().__init__('sim_map_ground_display_filter')
        self.declare_parameter('band_half_width', 0.06)
        self.declare_parameter('bin_size', 0.05)
        self.declare_parameter('input_topic', '/sim/lio/map')
        self.declare_parameter('output_topic', '/sim/lio/map_no_floor')
        self.band = float(self.get_parameter('band_half_width').value)
        self.bin_size = float(self.get_parameter('bin_size').value)
        if not (0 < self.band <= 0.3 and 0 < self.bin_size <= 0.3):
            raise ValueError('Invalid floor display filter size')
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.publisher = self.create_publisher(PointCloud2, self.get_parameter('output_topic').value, qos)
        self.subscriber = self.create_subscription(PointCloud2, self.get_parameter('input_topic').value, self.convert, qos)

    def convert(self, msg):
        try:
            xyz = np.asarray(point_cloud2.read_points_numpy(msg, field_names=['x','y','z'], skip_nans=True), dtype=np.float32).reshape(-1, 3)
            filtered = xyz
            if len(xyz) >= 100:
                bins = np.floor(xyz[:,2] / self.bin_size).astype(np.int64)
                keys, counts = np.unique(bins, return_counts=True)
                index = int(np.argmax(counts))
                if counts[index] >= max(30, int(len(xyz) * 0.1)):
                    ground = float(np.median(xyz[bins == keys[index], 2]))
                    filtered = xyz[np.abs(xyz[:,2] - ground) > self.band]
                    self.get_logger().info(f'Display floor band z={ground:.3f} ± {self.band:.3f} m: {len(xyz)} -> {len(filtered)} points', throttle_duration_sec=30.0)
                else:
                    self.get_logger().warning('No dominant floor band; displaying unfiltered points', throttle_duration_sec=30.0)
            self.publisher.publish(point_cloud2.create_cloud_xyz32(msg.header, filtered))
        except (ValueError, TypeError, AssertionError) as exc:
            self.get_logger().error(f'Cannot filter display map: {exc}', throttle_duration_sec=10.0)

def main():
    rclpy.init(); node = GroundDisplayFilter()
    try: rclpy.spin(node)
    except KeyboardInterrupt: pass
    finally:
        node.destroy_node()
        if rclpy.ok(): rclpy.shutdown()
if __name__ == '__main__': main()

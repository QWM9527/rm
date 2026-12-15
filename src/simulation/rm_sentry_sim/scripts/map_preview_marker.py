#!/usr/bin/env python3
"""Publish the approximate preview map as RViz marker cubes (shader fallback)."""
from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Point
from std_msgs.msg import ColorRGBA
from visualization_msgs.msg import Marker
from PIL import Image
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy


class PreviewMarker(Node):
    def __init__(self):
        super().__init__('sim_preview_marker')
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.pub = self.create_publisher(Marker, '/sim/preview_map_markers', qos)
        path = Path(get_package_share_directory('rm_sentry_sim')) / 'maps/arena_preview.pgm'
        image = Image.open(path).convert('L')
        width, height = image.size
        marker = Marker()
        marker.header.frame_id = 'sim_odom'
        marker.ns = 'arena_preview_not_for_navigation'
        marker.id = 0
        marker.type = Marker.CUBE_LIST
        marker.action = Marker.ADD
        marker.pose.orientation.w = 1.0
        marker.scale.x = marker.scale.y = 0.05
        marker.scale.z = 0.01
        for row in range(height):
            for col in range(width):
                value = image.getpixel((col, row))
                marker.points.append(Point(x=-6.5 + (col+0.5)*0.05, y=-4.5 + (height-row-0.5)*0.05, z=-0.03))
                gray = 0.05 if value < 50 else (0.55 if value < 240 else 0.95)
                marker.colors.append(ColorRGBA(r=gray, g=gray, b=gray, a=1.0))
        self.pub.publish(marker)
        self.get_logger().info(f'Published preview markers for {width}x{height} cells')


def main():
    rclpy.init()
    node = PreviewMarker()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()

#!/usr/bin/env python3
"""Render known occupancy cells as markers for RViz drivers with map shader issues."""
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from nav_msgs.msg import OccupancyGrid
from visualization_msgs.msg import Marker, MarkerArray
from geometry_msgs.msg import Point

class MapMarker(Node):
    def __init__(self):
        super().__init__('sim_2d_map_marker')
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
        self.pub = self.create_publisher(MarkerArray, '/sim/map_2d_markers', qos)
        self.sub = self.create_subscription(OccupancyGrid, '/map', self.convert, qos)

    def convert(self, grid):
        markers = []
        for mid, name, color in ((0, 'free', (0.72, 0.75, 0.76)), (1, 'occupied', (0.04, 0.04, 0.04))):
            m = Marker(); m.header = grid.header; m.ns = name; m.id = mid
            m.type = Marker.CUBE_LIST; m.action = Marker.ADD
            m.pose = grid.info.origin
            m.scale.x = m.scale.y = grid.info.resolution; m.scale.z = 0.012
            m.color.r, m.color.g, m.color.b = color; m.color.a = 1.0
            markers.append(m)
        width = grid.info.width; step = grid.info.resolution
        for i, value in enumerate(grid.data):
            target = 0 if 0 <= value <= 25 else 1 if value >= 65 else None
            if target is None: continue
            p = Point(); p.x = (i % width + 0.5) * step; p.y = (i // width + 0.5) * step
            markers[target].points.append(p)
        self.pub.publish(MarkerArray(markers=markers))

def main():
    rclpy.init(); node = MapMarker()
    try: rclpy.spin(node)
    except KeyboardInterrupt: pass
    finally:
        node.destroy_node()
        if rclpy.ok(): rclpy.shutdown()
if __name__ == '__main__': main()

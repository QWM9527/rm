#!/usr/bin/env python3
"""Wait until the Gazebo scene is actually publishing clock, odom and lidar."""
import argparse
import os
import sys
import time

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import PointCloud2


class SceneProbe(Node):
    def __init__(self):
        super().__init__('wait_sim_scene_ready')
        self.clock_count = 0
        self.clock_first = None
        self.clock_last = None
        self.odom_received = 0
        self.odom_at = None
        self.lidar_received = 0
        self.lidar_at = None
        self.create_subscription(Clock, '/clock', self.on_clock, qos_profile_sensor_data)
        self.create_subscription(Odometry, '/sim/ground_truth/odom', self.on_odom, qos_profile_sensor_data)
        self.create_subscription(PointCloud2, '/sim/lidar3d/points', self.on_lidar, qos_profile_sensor_data)

    def on_clock(self, msg):
        stamp = msg.clock.sec + msg.clock.nanosec * 1e-9
        if self.clock_first is None:
            self.clock_first = stamp
        self.clock_last = stamp
        self.clock_count += 1

    def on_odom(self, _msg):
        self.odom_received += 1
        self.odom_at = time.monotonic()

    def on_lidar(self, _msg):
        self.lidar_received += 1
        self.lidar_at = time.monotonic()

    def ready(self):
        now = time.monotonic()
        clock_ok = (self.clock_count >= 3 and self.clock_first is not None and self.clock_last is not None
                    and self.clock_last - self.clock_first >= 0.5)
        odom_ok = self.odom_received >= 3 and self.odom_at is not None and now - self.odom_at < 1.5
        lidar_ok = self.lidar_received >= 1 and self.lidar_at is not None and now - self.lidar_at < 3.0
        return clock_ok and odom_ok and lidar_ok


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--timeout', type=float, default=60.0)
    args = parser.parse_args()
    rclpy.init()
    probe = SceneProbe()
    end = time.monotonic() + args.timeout
    while time.monotonic() < end:
        rclpy.spin_once(probe, timeout_sec=0.1)
        if probe.ready():
            print('ready: /clock advancing, /sim/ground_truth/odom flowing, /sim/lidar3d/points flowing', flush=True)
            return 0
    print('not_ready: clock=%s odom=%d lidar=%d' %
          ([probe.clock_first, probe.clock_last] if probe.clock_first is not None else [],
           probe.odom_received, probe.lidar_received),
          file=sys.stderr, flush=True)
    return 1


if __name__ == '__main__':
    code = main()
    sys.stdout.flush()
    sys.stderr.flush()
    os._exit(code)

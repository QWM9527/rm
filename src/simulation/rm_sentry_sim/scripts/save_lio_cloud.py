#!/usr/bin/env python3
"""Accumulate voxel-filtered Point-LIO scans and save a simulation PCD on request."""
from pathlib import Path
import time
import signal

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from std_srvs.srv import Trigger
from std_msgs.msg import Header


class CloudMap(Node):
    def __init__(self):
        super().__init__('sim_lio_cloud_map')
        self.declare_parameter('directory', str(Path.home() / 'rm/sim_maps'))
        self.declare_parameter('voxel_size', 0.1)
        self.declare_parameter('max_voxels', 300000)
        self.declare_parameter('initial_pcd', '')
        self.directory = Path(self.get_parameter('directory').value).expanduser()
        self.voxel = float(self.get_parameter('voxel_size').value)
        self.limit = int(self.get_parameter('max_voxels').value)
        if not np.isfinite(self.voxel) or self.voxel <= 0 or self.limit <= 0:
            raise ValueError('voxel_size and max_voxels must be positive')
        self.points = {}
        initial = self.get_parameter('initial_pcd').value
        if initial:
            raw = Path(initial).expanduser().read_bytes()
            header, binary = raw.split(b'DATA binary\n', 1)
            if b'coordinates: camera_init' not in header or b'FIELDS x y z\n' not in header or len(binary) % 12:
                raise ValueError('Only a compatible saved camera_init XYZ PCD can be restored')
            xyz = np.frombuffer(binary, dtype='<f4').reshape(-1, 3)
            if len(xyz) > self.limit or not np.isfinite(xyz).all():
                raise ValueError('Invalid or oversized saved point cloud')
            for p in xyz:
                self.points[tuple(np.floor(p / self.voxel).astype(np.int64))] = tuple(float(v) for v in p)
            self.get_logger().info(f'Restored {len(self.points)} points from {initial}; use only with the same running Point-LIO instance')
        self.full_logged = False
        self.last_clock = None
        self.last_clock_msg = None
        self.reset_pending = False
        self.publisher_gid = None
        self.create_subscription(Clock, '/clock', self.clock,
                                 QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT))
        self.create_subscription(PointCloud2, '/cloud_registered', self.cloud, 20)
        self.create_service(Trigger, '/sim/save_pointcloud', self.save)
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.map_publisher = self.create_publisher(PointCloud2, '/sim/lio/map', qos)
        self.create_timer(3.0, self.publish_map)
        self.get_logger().info(f'Accumulating camera_init points, voxel={self.voxel} m, cap={self.limit}; call /sim/save_pointcloud')

    def clock(self, msg):
        self.last_clock_msg = msg.clock
        now = msg.clock.sec + msg.clock.nanosec * 1e-9
        rewound = self.last_clock is not None and now < self.last_clock - 0.5
        self.last_clock = now
        if rewound and not self.reset_pending:
            self.rotate_segment('Simulation time rewound')

    def publish_map(self):
        if self.last_clock_msg is None:
            return
        h = Header(); h.frame_id = 'camera_init'; h.stamp = self.last_clock_msg
        xyz = np.asarray(list(self.points.values()), dtype=np.float32).reshape(-1, 3)
        self.map_publisher.publish(point_cloud2.create_cloud_xyz32(h, xyz))

    def rotate_segment(self, reason):
        if not self.points:
            self.get_logger().warning(reason + '; starting a new empty map segment')
            return
        self.reset_pending = True
        response = self.save(None, Trigger.Response())
        if response.success:
            self.get_logger().warning(reason + '; previous segment automatically saved: ' + response.message)
        else:
            self.get_logger().error(reason + '; map accumulation paused to protect unsaved points. Call /sim/save_pointcloud after fixing the output directory: ' + response.message)

    def cloud(self, msg, info):
        if self.reset_pending:
            return
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if self.last_clock is not None and stamp > self.last_clock + 0.5:
            return
        if msg.header.frame_id != 'camera_init':
            self.get_logger().warning(f'Ignoring point cloud in unexpected frame {msg.header.frame_id!r}', throttle_duration_sec=10.0)
            return
        # Jazzy's Python MessageInfo does not expose publisher_gid. Use the
        # discovery graph and refuse ambiguous streams instead of mixing maps.
        endpoints = self.get_publishers_info_by_topic('/cloud_registered')
        if len(endpoints) != 1:
            self.get_logger().warning('Registered-cloud publisher is absent or ambiguous; accumulation paused', throttle_duration_sec=10.0)
            return
        gid = bytes(endpoints[0].endpoint_gid)
        if self.publisher_gid is None:
            self.publisher_gid = gid
        elif gid != self.publisher_gid:
            self.publisher_gid = gid
            self.rotate_segment('Point-LIO publisher changed')
            if self.reset_pending:
                return
        try:
            data = point_cloud2.read_points_numpy(msg, field_names=['x', 'y', 'z'], skip_nans=True)
        except (ValueError, AssertionError) as exc:
            self.get_logger().warning(f'Cannot read point cloud: {exc}', throttle_duration_sec=10.0)
            return
        xyz = np.asarray(data).reshape(-1, 3)
        xyz = xyz[np.isfinite(xyz).all(axis=1) & (np.abs(xyz) < 10000).all(axis=1)]
        if len(xyz) == 0:
            return
        indices = np.floor(xyz / self.voxel).astype(np.int64)
        _, selected = np.unique(indices, axis=0, return_index=True)
        for idx in selected:
            key = tuple(indices[idx])
            if key in self.points:
                continue
            if len(self.points) >= self.limit:
                if not self.full_logged:
                    self.get_logger().warning('Voxel limit reached; new points will be ignored until restart')
                    self.full_logged = True
                break
            self.points[key] = tuple(float(x) for x in xyz[idx])

    def save(self, request, response):
        del request
        if not self.points:
            response.success = False
            response.message = 'No registered points received in camera_init; start Point-LIO and wait for data.'
            return response
        try:
            self.directory.mkdir(parents=True, exist_ok=True)
            path = self.directory / f'point_lio_sim_{time.time_ns()}.pcd'
            data = np.asarray(list(self.points.values()), dtype='<f4')
            header = ('# Point-LIO simulation registered scans; coordinates: camera_init\n'
                      '# Not a calibrated map or a 2D navigation map\n'
                      'VERSION .7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\n'
                      f'WIDTH {len(data)}\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\nPOINTS {len(data)}\nDATA binary\n')
            with path.open('xb') as f:
                f.write(header.encode('ascii'))
                f.write(data.tobytes())
            response.success = True
            response.message = f'Saved {len(data)} voxel-filtered points in camera_init to {path}'
            self.get_logger().info(response.message)
            if self.reset_pending:
                self.points.clear()
                self.full_logged = False
                self.reset_pending = False
                self.get_logger().info('Previous segment saved; collecting the new map segment')
        except (OSError, ValueError) as exc:
            response.success = False
            response.message = f'Could not save point cloud: {exc}'
        return response


def main():
    rclpy.init()
    node = CloudMap()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()

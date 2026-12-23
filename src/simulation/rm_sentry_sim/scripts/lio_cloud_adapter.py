#!/usr/bin/env python3
"""Convert simultaneous Gazebo frames to Point-LIO's Velodyne field layout.

A fixed, tiny positive time is used solely to prevent this Point-LIO revision
from inventing a rotating-scan timing model when every point is simultaneous.
It is not a sensor firing time and must never be used with real lidar data.
"""
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy._rclpy_pybind11 import RCLError
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2, PointField
from sensor_msgs_py import point_cloud2

FIELDS = [PointField(name=name, offset=offset, datatype=datatype, count=1) for name, offset, datatype in [
    ('x',0,PointField.FLOAT32), ('y',4,PointField.FLOAT32), ('z',8,PointField.FLOAT32),
    ('intensity',12,PointField.FLOAT32), ('time',16,PointField.FLOAT32), ('ring',20,PointField.UINT16)]]


class LioCloudAdapter(Node):
    def __init__(self):
        super().__init__('sim_lio_cloud_adapter')
        self.publisher = self.create_publisher(PointCloud2, '/sim/lio/points', qos_profile_sensor_data)
        self.subscription = self.create_subscription(PointCloud2, '/sim/lidar3d/points', self.convert, qos_profile_sensor_data)
        self.get_logger().info('Converting simultaneous simulation points; time=1 microsecond is a compatibility sentinel, not acquisition timing')

    def convert(self, message):
        try:
            names = ['x','y','z','intensity','ring']
            available = {f.name for f in message.fields}
            if not set(names).issubset(available):
                raise ValueError(f'missing fields: {set(names)-available}')
            data = point_cloud2.read_points(message, field_names=names, skip_nans=False)
            valid = np.isfinite(data['x']) & np.isfinite(data['y']) & np.isfinite(data['z']) & np.isfinite(data['intensity'])
            data = data[valid]
            if len(data) == 0:
                self.get_logger().warning('Skipped empty scan', throttle_duration_sec=5.0)
                return
            out = np.zeros(len(data), dtype=point_cloud2.dtype_from_fields(FIELDS, point_step=24))
            for field in names:
                out[field] = data[field]
            # Point-LIO checks whether the last point time is strictly positive.
            # Same value for every point keeps the frame effectively instantaneous.
            out['time'] = 1e-6
            result = point_cloud2.create_cloud(message.header, FIELDS, out, point_step=24)
            result.is_dense = True
            self.publisher.publish(result)
        except (ValueError, TypeError, IndexError, AssertionError) as exc:
            self.get_logger().error(f'Unable to convert simulation cloud: {exc}', throttle_duration_sec=5.0)


def main():
    rclpy.init()
    node = LioCloudAdapter()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    except RCLError:
        if rclpy.ok():
            raise
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()

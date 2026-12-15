#!/usr/bin/env python3
"""Simulation-only map using instantaneous lidar plus Gazebo ground-truth odometry.

This bypasses localization and is not suitable for a real robot.  Input timestamps
must match; simulation clock resets pause accumulation until restart.
"""
from collections import deque
from pathlib import Path
import time

import numpy as np
from scipy.spatial.transform import Rotation
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, qos_profile_sensor_data
from rosgraph_msgs.msg import Clock
from nav_msgs.msg import Odometry
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Header
from std_srvs.srv import Trigger

OFFSET = np.array([0.05575972, -0.16627114, 0.15428337])

class TruthMap(Node):
    def __init__(self):
        super().__init__('sim_truth_cloud_map')
        self.declare_parameter('directory', str(Path.home()/'rm/sim_maps'))
        self.declare_parameter('voxel_size', 0.1)
        self.declare_parameter('max_voxels', 300000)
        self.declare_parameter('initial_pcd', '')
        self.directory=Path(self.get_parameter('directory').value).expanduser()
        self.voxel=float(self.get_parameter('voxel_size').value)
        self.limit=int(self.get_parameter('max_voxels').value)
        if not np.isfinite(self.voxel) or self.voxel<=0 or self.limit<=0: raise ValueError('Invalid voxel parameters')
        self.points={};self.odom=deque(maxlen=500);self.pending=deque(maxlen=8)
        initial=self.get_parameter('initial_pcd').value
        if initial:
            raw=Path(initial).expanduser().read_bytes();header,binary=raw.split(b'DATA binary\n',1)
            if b'SIMULATION ONLY: Gazebo ground-truth-assisted lidar map; frame: sim_odom' not in header or b'FIELDS x y z\n' not in header or len(binary)%12:
                raise ValueError('Only a compatible sim_odom truth map can be restored')
            xyz=np.frombuffer(binary,dtype='<f4').reshape(-1,3)
            if len(xyz)>self.limit or not np.isfinite(xyz).all():raise ValueError('Invalid or oversized map')
            for p in xyz:self.points[tuple(np.floor(p/self.voxel).astype(np.int64))]=tuple(float(v) for v in p)
            self.get_logger().warning(f'Restored {len(self.points)} voxels from {initial}; only valid in the same unchanged Gazebo world frame')
        self.clock_msg=None;self.last_clock=None;self.paused=False;self.last_accepted=None
        self.accepted=0;self.dropped=0;self.full=False
        reliable=QoSProfile(depth=1,reliability=ReliabilityPolicy.RELIABLE,durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.publisher=self.create_publisher(PointCloud2,'/sim/truth_map',reliable)
        self.create_subscription(Clock,'/clock',self.clock,qos_profile_sensor_data)
        self.create_subscription(Odometry,'/sim/ground_truth/odom',self.odometry,qos_profile_sensor_data)
        self.create_subscription(PointCloud2,'/sim/lidar3d/points',self.cloud,qos_profile_sensor_data)
        self.create_service(Trigger,'/sim/save_truth_map',self.save)
        self.create_timer(.15,self.process);self.create_timer(3.,self.publish_map)
        self.get_logger().warning('Simulation-only 3D map uses Gazebo ground-truth odometry; not real localization')

    @staticmethod
    def stamp(stamp): return stamp.sec+stamp.nanosec*1e-9

    def clock(self,msg):
        now=self.stamp(msg.clock);self.clock_msg=msg.clock
        if self.last_clock is not None and now < self.last_clock-.5:
            self.paused=True;self.pending.clear();self.odom.clear()
            self.get_logger().error('Simulation time reset: accumulation paused; save current map and restart this mapper')
        self.last_clock=now

    def odometry(self,msg):
        if self.paused or msg.header.frame_id!='sim_odom':return
        t=self.stamp(msg.header.stamp);p=msg.pose.pose.position;q=msg.pose.pose.orientation
        pose=np.array([p.x,p.y,p.z,q.x,q.y,q.z,q.w],dtype=float)
        if not np.isfinite(pose).all() or np.linalg.norm(pose[3:])<.99:return
        self.odom.append((t,pose))

    def cloud(self,msg):
        if self.paused:return
        t=self.stamp(msg.header.stamp)
        if msg.header.frame_id!='sim_lidar3d_link':
            self.get_logger().warning(f'Unexpected sensor frame {msg.header.frame_id!r}',throttle_duration_sec=10.);return
        if self.last_accepted is not None and t<=self.last_accepted:return
        if len(self.pending)==self.pending.maxlen:self.dropped+=1
        self.pending.append((time.monotonic(),t,msg))

    def process(self):
        if self.paused or not self.odom:return
        while self.pending:
            arrival,t,msg=self.pending[0]
            best=min(self.odom,key=lambda item:abs(item[0]-t));delta=abs(best[0]-t)
            if delta>.075:
                if time.monotonic()-arrival<3. and self.odom[-1][0]<t:break
                self.pending.popleft();self.dropped+=1;continue
            self.pending.popleft()
            try:
                xyz=point_cloud2.read_points_numpy(msg,field_names=['x','y','z'],skip_nans=True)
                xyz=np.asarray(xyz,dtype=np.float64).reshape(-1,3)
                xyz=xyz[np.isfinite(xyz).all(axis=1)&(np.abs(xyz)<100).all(axis=1)]
                if not len(xyz):continue
                pose=best[1];world=Rotation.from_quat(pose[3:]).apply(xyz+OFFSET)+pose[:3]
                indexes=np.floor(world/self.voxel).astype(np.int64)
                _,unique=np.unique(indexes,axis=0,return_index=True)
                for i in unique:
                    key=tuple(indexes[i])
                    if key not in self.points:
                        if len(self.points)>=self.limit:
                            if not self.full:self.get_logger().warning('Voxel limit reached');self.full=True
                            break
                        self.points[key]=tuple(float(v) for v in world[i])
                self.last_accepted=t;self.accepted+=1
            except (ValueError,TypeError,AssertionError) as exc:
                self.dropped+=1;self.get_logger().warning(f'Scan rejected: {exc}',throttle_duration_sec=10.)

    def publish_map(self):
        if self.clock_msg is None:return
        h=Header();h.frame_id='sim_odom';h.stamp=self.clock_msg
        xyz=np.asarray(list(self.points.values()),dtype=np.float32).reshape(-1,3)
        self.publisher.publish(point_cloud2.create_cloud_xyz32(h,xyz))
        self.get_logger().info(f'{len(self.points)} voxels, {self.accepted} scans accepted, {self.dropped} scans dropped',throttle_duration_sec=30.)

    def save(self,request,response):
        del request
        if not self.points:response.success=False;response.message='No synchronized simulated scans yet';return response
        try:
            self.directory.mkdir(parents=True,exist_ok=True);path=self.directory/f'sim_truth_3d_{time.time_ns()}.pcd'
            data=np.asarray(list(self.points.values()),dtype='<f4')
            header=('# SIMULATION ONLY: Gazebo ground-truth-assisted lidar map; frame: sim_odom\n'
                    '# Approximate generic lidar, not real localization\n'
                    'VERSION .7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\n'
                    f'WIDTH {len(data)}\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\nPOINTS {len(data)}\nDATA binary\n')
            with path.open('xb') as f:f.write(header.encode('ascii'));f.write(data.tobytes())
            response.success=True;response.message=f'Saved {len(data)} voxels to {path}; scans accepted={self.accepted}, dropped={self.dropped}'
        except (OSError,ValueError) as exc:response.success=False;response.message=str(exc)
        return response

def main():
    rclpy.init();node=TruthMap()
    try:rclpy.spin(node)
    except KeyboardInterrupt:pass
    finally:
        node.destroy_node()
        if rclpy.ok():rclpy.shutdown()
if __name__=='__main__':main()

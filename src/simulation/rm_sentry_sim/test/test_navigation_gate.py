import math
import sys
from pathlib import Path

import rclpy
from geometry_msgs.msg import TransformStamped, Twist
from nav_msgs.msg import Odometry
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import PointCloud2
from sentry_interfaces.msg import SafetyStatus
from std_msgs.msg import Bool

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'scripts'))
from sim_navigation_gate import Gate


def test_drift_injection_stops_velocity(monkeypatch):
    rclpy.init()
    gate=Gate()
    try:
        published=[]
        tf=TransformStamped()
        monkeypatch.setattr(gate.buffer,'lookup_transform',lambda *args:tf)
        monkeypatch.setattr(gate.pub,'publish',published.append)
        gate.odom(Odometry())
        gate.on_clock(Clock())
        gate.terrain(PointCloud2())
        cmd=Twist()
        cmd.linear.x=.2
        for offset,degrees in [(0,0),(1.09,0),(0,55.4),(1.09,55.4),(math.nan,0),(0,0)]:
            tf.transform.translation.x=float(offset)
            tf.transform.rotation.z=math.sin(math.radians(degrees)/2)
            tf.transform.rotation.w=math.cos(math.radians(degrees)/2)
            gate.command(cmd)
            gate.tick()
            assert published[-1]==(Twist() if offset or degrees else cmd)
    finally:
        gate.destroy_node()
        rclpy.try_shutdown()


def test_gate_rejects_old_and_future_sensor_stamps(monkeypatch):
    rclpy.init()
    gate=Gate()
    try:
        outputs=[]
        warnings=[]
        monkeypatch.setattr(gate.pub,'publish',outputs.append)
        monkeypatch.setattr(gate.get_logger(),'warning',warnings.append)
        tf=TransformStamped()
        tf.header.stamp.sec=10
        monkeypatch.setattr(gate.buffer,'lookup_transform',lambda *args:tf)
        clock=Clock()
        clock.clock.sec=10
        gate.on_clock(clock)
        cmd=Twist()
        cmd.linear.x=.2
        for odom_sec,terrain_sec in [(8,10),(12,10),(10,8),(10,12)]:
            for recovering in (False,True):
                odom=Odometry()
                odom.header.stamp.sec=10 if recovering else odom_sec
                terrain=PointCloud2()
                terrain.header.stamp.sec=10 if recovering else terrain_sec
                gate.odom(odom)
                gate.terrain(terrain)
                gate.command(cmd)
                gate.tick()
                assert outputs[-1]==(cmd if recovering else Twist())
                if not recovering:
                    assert f'odom_age={10-odom_sec:.3f}' in warnings[-1]
                    assert f'terrain_age={10-terrain_sec:.3f}' in warnings[-1]
    finally:
        gate.destroy_node()
        rclpy.try_shutdown()


def test_reference_interpolates_across_yaw_wrap_and_rejects_gaps():
    rclpy.init()
    gate=Gate()
    try:
        def sample(ms,x,heading):
            odom=Odometry()
            odom.header.stamp.nanosec=ms*1000000
            odom.pose.pose.position.x=float(x)
            half=math.radians(heading)/2
            odom.pose.pose.orientation.z=math.sin(half)
            odom.pose.pose.orientation.w=math.cos(half)
            gate.odom(odom)

        sample(100,0,179)
        sample(150,1,-179)
        x,y,yaw=gate.reference(.125)
        assert math.isclose(x,.5) and y==0 and math.isclose(yaw,math.pi)
        assert gate.reference(.16) is None
        sample(300,2,0)
        assert gate.reference(.2) is None
        sample(10,0,0)
        assert gate.reference(.125) is None
    finally:
        gate.destroy_node()
        rclpy.try_shutdown()


def test_estop_latches_until_safety_normal(monkeypatch):
    rclpy.init()
    gate=Gate()
    try:
        published=[]
        tf=TransformStamped()
        monkeypatch.setattr(gate.buffer,'lookup_transform',lambda *args:tf)
        monkeypatch.setattr(gate.pub,'publish',published.append)
        gate.odom(Odometry())
        gate.on_clock(Clock())
        gate.terrain(PointCloud2())
        cmd=Twist();cmd.linear.x=.2
        gate.command(cmd)
        gate.tick()
        assert published[-1]==cmd
        gate.on_estop(Bool(data=True));gate.tick()
        assert published[-1]==Twist()
        gate.on_estop(Bool(data=False));gate.tick()
        assert published[-1]==Twist()
        gate.on_safety(SafetyStatus(source_version=1,state='SAFE_STOP',motion_permitted=False))
        gate.tick();assert published[-1]==Twist()
        gate.on_safety(SafetyStatus(source_version=1,state='NORMAL',motion_permitted=True))
        gate.tick();assert published[-1]==cmd
        gate.on_safety(SafetyStatus(source_version=1,state='APPROACH_TUNNEL',motion_permitted=True))
        gate.tick();assert published[-1]==cmd
        gate.on_safety(SafetyStatus(source_version=1,state='STOP_AND_FOLD',motion_permitted=False))
        gate.tick();assert published[-1]==Twist()
    finally:
        gate.destroy_node()
        rclpy.try_shutdown()

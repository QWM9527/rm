import math
import sys
from pathlib import Path

import rclpy
from geometry_msgs.msg import TransformStamped, Twist
from nav_msgs.msg import Odometry
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import PointCloud2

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

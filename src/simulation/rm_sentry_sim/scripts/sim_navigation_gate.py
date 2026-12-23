#!/usr/bin/env python3
"""Temporary, simulation-only guarded velocity relay for short navigation tests.

Uses Gazebo truth as a localization cross-check, not as the navigation pose.
This is not an appropriate safety mechanism for a physical robot.
"""
import math,time
from collections import deque
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from rclpy.executors import ExternalShutdownException
from rclpy._rclpy_pybind11 import RCLError
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import PointCloud2
from sentry_interfaces.msg import SafetyStatus
from std_msgs.msg import Bool
from tf2_ros import Buffer,TransformListener,TransformException

def yaw(q):return math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
def stamp(t):return t.sec+t.nanosec*1e-9

class Gate(Node):
    def __init__(self):
        super().__init__('sim_navigation_gate')
        self.declare_parameter('max_seconds',120.0);self.declare_parameter('max_distance',0.7)
        self.started=time.monotonic();self.initial=None;self.truth=None;self.clock=None;self.scan=None;self.cmd=None
        self.history=deque(maxlen=32)
        self.estop_latched=False;self.await_safety=False;self.safety_ok=True;self.safety_seen=False
        self.reason='waiting for data';self.buffer=Buffer();self.listener=TransformListener(self.buffer,self)
        self.pub=self.create_publisher(Twist,'/sim/cmd_vel',10)
        self.create_subscription(Twist,'/sim/nav_cmd_vel_test',self.command,10)
        self.create_subscription(Odometry,'/sim/ground_truth/odom',self.odom,qos_profile_sensor_data)
        self.create_subscription(Clock,'/clock',self.on_clock,qos_profile_sensor_data)
        self.create_subscription(PointCloud2,'/terrain_map',self.terrain,qos_profile_sensor_data)
        self.create_subscription(Bool,'/safety/estop',self.on_estop,10)
        self.create_subscription(SafetyStatus,'/safety/status',self.on_safety,10)
        self.create_timer(.1,self.tick)
        self.get_logger().warning('SIMULATION ONLY: truth cross-check and short-distance watchdog enabled')
    def command(self,m):self.cmd=(time.monotonic(),m)
    def on_estop(self,m):
        if m.data:
            self.estop_latched=True;self.await_safety=True
        else:
            self.estop_latched=False
    def on_safety(self,m):
        self.safety_seen=True
        self.safety_ok=bool(m.source_version==1 and m.motion_permitted)
        if self.await_safety and not self.estop_latched and self.safety_ok and m.state=='NORMAL':
            self.await_safety=False
    def odom(self,m):
        self.truth=(time.monotonic(),m)
        ts=stamp(m.header.stamp)
        if self.history and ts<self.history[-1][0]:
            self.history.clear()
        self.history.append((ts,m.pose.pose))

    def reference(self,ts):
        # Truth arrives at 20 Hz. Never extrapolate through a missing sample.
        for i,(t,p) in enumerate(self.history):
            if abs(t-ts)<1e-5:
                return p.position.x,p.position.y,yaw(p.orientation)
            if t>ts:
                if not i:return None
                t0,a=self.history[i-1]
                if t-t0>.075:return None
                u=(ts-t0)/(t-t0)
                h=yaw(a.orientation)
                dh=yaw(p.orientation)-h
                return (a.position.x+u*(p.position.x-a.position.x),
                        a.position.y+u*(p.position.y-a.position.y),
                        h+u*math.atan2(math.sin(dh),math.cos(dh)))
        return None
    def on_clock(self,m):self.clock=(time.monotonic(),stamp(m.clock))
    def terrain(self,m):self.scan=(time.monotonic(),stamp(m.header.stamp))
    def tick(self):
        now=time.monotonic();out=Twist();why=None
        if now-self.started>self.get_parameter('max_seconds').value:why='test time limit'
        elif self.await_safety:why='emergency stop'
        elif self.safety_seen and not self.safety_ok:why='safety status blocks motion'
        elif not self.truth or not self.clock or not self.scan or not self.cmd:why='waiting for inputs'
        elif now-self.truth[0]>3 or now-self.clock[0]>3 or now-self.scan[0]>5 or now-self.cmd[0]>.5:why='stale input'
        else:
            m=self.truth[1];p=m.pose.pose.position;q=m.pose.pose.orientation;sim=self.clock[1]
            odom_age=sim-stamp(m.header.stamp)
            terrain_age=sim-self.scan[1]
            if abs(odom_age)>0.8 or abs(terrain_age)>1.0:
                why='stale simulation timestamp'
                if self.reason!=why:
                    self.get_logger().warning(
                        f'clock={sim:.3f} odom_age={odom_age:.3f} terrain_age={terrain_age:.3f} '
                        f'wall_age(clock/odom/terrain)={now-self.clock[0]:.3f}/'
                        f'{now-self.truth[0]:.3f}/{now-self.scan[0]:.3f}')
            elif not all(math.isfinite(v) for v in (p.x,p.y,p.z,q.x,q.y,q.z,q.w)):why='invalid truth pose'
            else:
                if self.initial is None:self.initial=(p.x,p.y)
                if math.hypot(p.x-self.initial[0],p.y-self.initial[1])>self.get_parameter('max_distance').value:why='test distance limit'
                else:
                    try:
                        t=self.buffer.lookup_transform('sim_lio_map','sim_lio_imu',Time())
                        ref=self.reference(stamp(t.header.stamp))
                        pos=t.transform.translation;rot=t.transform.rotation
                        if not all(math.isfinite(v) for v in (pos.x,pos.y,pos.z,rot.x,rot.y,rot.z,rot.w)):why='invalid localization pose'
                        elif abs(sim-stamp(t.header.stamp))>.25:why='stale localization transform'
                        elif ref is None or not all(map(math.isfinite,ref)):why='missing synchronized reference'
                        elif math.hypot(pos.x-ref[0],pos.y-ref[1])>.25:why='localization differs from simulation truth'
                        elif abs(math.atan2(math.sin(yaw(rot)-ref[2]),math.cos(yaw(rot)-ref[2])))>.35:why='heading differs from simulation truth'
                        else:
                            c=self.cmd[1];values=(c.linear.x,c.linear.y,c.angular.z)
                            if not all(math.isfinite(v) for v in values):why='invalid velocity'
                            else:
                                out.linear.x=max(-1.,min(1.,c.linear.x));out.linear.y=max(-1.,min(1.,c.linear.y));out.angular.z=max(-2.,min(2.,c.angular.z))
                    except TransformException:why='missing localization transform'
        self.pub.publish(out)
        why=why or 'active'
        if why!=self.reason:self.get_logger().info(f'Navigation gate: {why}');self.reason=why

def main():
    rclpy.init();n=Gate()
    try:rclpy.spin(n)
    except (KeyboardInterrupt,ExternalShutdownException):pass
    except RCLError:
        if rclpy.ok():raise
    finally:
        if rclpy.ok():n.pub.publish(Twist())
        n.destroy_node();rclpy.try_shutdown()
if __name__=='__main__':main()

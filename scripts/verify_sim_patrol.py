#!/usr/bin/env python3
"""Run the repository patrol once in the already active Gazebo navigation stack."""
import json,sys,time
from pathlib import Path
import rclpy
from rclpy.executors import SingleThreadedExecutor, ExternalShutdownException
from rclpy._rclpy_pybind11 import RCLError
from rclpy.qos import qos_profile_sensor_data
from nav_msgs.msg import Odometry
from std_msgs.msg import Bool
from rm_sentry_control.patrol import Patrol
from rclpy.node import Node
rclpy.init(args=['--ros-args','-p','global_frame:=sim_lio_map','-p','use_sim_time:=true','-p','waypoints:=[-4.0,-2.0,0.0,-3.30,-2.0,0.0,-3.55,-1.50,0.0]','-p','goal_timeout:=60.0','-p','max_retries:=0'])
n=Patrol();probe=Node('patrol_verification');ex=SingleThreadedExecutor();ex.add_node(n);ex.add_node(probe)
positions=[];completed=[];last_index=0;probe.create_subscription(Odometry,'/sim/ground_truth/odom',lambda m:positions.append([m.pose.pose.position.x,m.pose.pose.position.y]),qos_profile_sensor_data)
try:
    end=time.monotonic()+5
    while time.monotonic()<end:ex.spin_once(timeout_sec=.05)
    if not positions:raise RuntimeError('No truth odometry')
    n.control(Bool(data=True));deadline=time.monotonic()+200
    while time.monotonic()<deadline and (n.active or n.pending or n.goal_handle):
        ex.spin_once(timeout_sec=.05)
        if n.index!=last_index:
            completed.append(dict(index=n.index,truth=positions[-1]));last_index=n.index
    report=dict(waypoint_endpoints=completed,path_length_m=sum(__import__('math').dist(a,b) for a,b in zip(positions,positions[1:])),status='passed' if n.index==3 and not n.active else 'failed',completed_waypoints=n.index,total_waypoints=3,start=positions[0],end=positions[-1],scope='Repository patrol plus Nav2 replan/follow tree, simplified Gazebo, no tunnel or tactical tree')
    path=Path('sim_maps')/f'repository_patrol_{time.time_ns()}.json';path.write_text(json.dumps(report,indent=2));print(json.dumps(report));print(path)
    if report['status']!='passed':
        raise SystemExit(1)
except (KeyboardInterrupt, ExternalShutdownException, RCLError):
    if rclpy.ok():
        raise
    sys.exit('Patrol interrupted by ROS shutdown')
finally:
    if rclpy.ok():
        n.stop()
    ex.shutdown();n.destroy_node();probe.destroy_node();rclpy.try_shutdown()

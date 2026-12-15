#!/usr/bin/env python3
"""Measure a bounded repository Nav2 test using independent simulation truth."""
import argparse,json,math,subprocess,time
from pathlib import Path
import rclpy
from rclpy.node import Node
from rclpy.time import Time
from rclpy.qos import qos_profile_sensor_data
from tf2_ros import Buffer,TransformListener,TransformException
from nav_msgs.msg import Odometry

p=argparse.ArgumentParser();p.add_argument('x',type=float);p.add_argument('y',type=float);a=p.parse_args()
rclpy.init();n=Node('repository_navigation_verification');buf=Buffer();listener=TransformListener(buf,n)
samples=[];errors=[]
def receive(m):
    pos=m.pose.pose.position
    if not all(math.isfinite(v) for v in (pos.x,pos.y,pos.z)):return
    samples.append([pos.x,pos.y,pos.z])
    try:
        t=buf.lookup_transform('sim_lio_map','sim_lio_imu',Time()).transform.translation
        errors.append(math.hypot(t.x-pos.x,t.y-pos.y))
    except TransformException:pass
n.create_subscription(Odometry,'/sim/ground_truth/odom',receive,qos_profile_sensor_data)
end=time.monotonic()+5
while time.monotonic()<end:rclpy.spin_once(n,timeout_sec=.05)
if not samples:raise SystemExit('No truth odometry, test not sent')
process=subprocess.Popen(['bash','scripts/sim_nav_goal.sh',str(a.x),str(a.y),'--yaw','0','--timeout','90'],stdout=subprocess.PIPE,stderr=subprocess.STDOUT,text=True)
try:
    while process.poll() is None:rclpy.spin_once(n,timeout_sec=.05)
    output=process.communicate()[0]
    endpoint=samples[-1];distance=math.dist(samples[0][:2],endpoint[:2]);error=math.hypot(endpoint[0]-a.x,endpoint[1]-a.y)
    report=dict(status='passed' if process.returncode==0 and distance>.05 and error<.25 else 'failed',goal=[a.x,a.y],start=samples[0],end=endpoint,net_motion_m=distance,truth_goal_error_m=error,max_localization_xy_error_m=max(errors) if errors else None,sample_count=len(samples),nav_returncode=process.returncode,output=output,scope='Simplified Gazebo robot, bounded Nav2 navigation, truth cross-check; no obstacle or tunnel acceptance')
    path=Path('sim_maps')/f'repository_navigation_{time.time_ns()}.json';path.write_text(json.dumps(report,indent=2));print(json.dumps(report,indent=2));print(path)
finally:
    if process.poll() is None:process.terminate();process.wait(timeout=15)
    n.destroy_node();rclpy.try_shutdown()

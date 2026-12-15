#!/usr/bin/env python3
"""Send one experimental simulation NavigateToPose goal (metres, radians)."""
import argparse,math,time
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.time import Time
from tf2_ros import Buffer,TransformListener,TransformException
from nav2_msgs.action import NavigateToPose

p=argparse.ArgumentParser(description=__doc__)
p.add_argument('x',type=float);p.add_argument('y',type=float)
p.add_argument('--yaw',type=float,default=None,help='goal yaw in radians; default is current heading')
p.add_argument('--timeout',type=float,default=120.0,help='wall-clock timeout in seconds')
a=p.parse_args()
if not all(math.isfinite(v) for v in (a.x,a.y,a.timeout)) or a.timeout<=0 or (a.yaw is not None and not math.isfinite(a.yaw)):p.error('coordinates and timeout must be finite')
rclpy.init();n=Node('sim_navigation_goal');buf=Buffer();listener=TransformListener(buf,n,spin_thread=False)
tf=None;deadline=time.monotonic()+20
while time.monotonic()<deadline:
    rclpy.spin_once(n,timeout_sec=.1)
    try:tf=buf.lookup_transform('sim_lio_map','sim_lio_imu',Time());break
    except TransformException:pass
if tf is None:raise SystemExit('No localization transform; goal not sent')
client=ActionClient(n,NavigateToPose,'/navigate_to_pose')
if not client.wait_for_server(timeout_sec=20):raise SystemExit('Navigation action unavailable')
goal=NavigateToPose.Goal();goal.pose.header.frame_id='sim_lio_map';goal.pose.pose.position.x=a.x;goal.pose.pose.position.y=a.y
if a.yaw is None:goal.pose.pose.orientation=tf.transform.rotation
else:goal.pose.pose.orientation.z=math.sin(a.yaw/2);goal.pose.pose.orientation.w=math.cos(a.yaw/2)
future=client.send_goal_async(goal);rclpy.spin_until_future_complete(n,future,timeout_sec=20)
if not future.done() or future.result() is None or not future.result().accepted:raise SystemExit('Navigation goal not accepted')
handle=future.result();result=handle.get_result_async();deadline=time.monotonic()+a.timeout
try:
    while not result.done() and time.monotonic()<deadline:rclpy.spin_once(n,timeout_sec=.2)
except KeyboardInterrupt:pass
if not result.done():
    cancel=handle.cancel_goal_async();rclpy.spin_until_future_complete(n,cancel,timeout_sec=10)
    print('Navigation cancelled after interruption or timeout');code=1
else:
    response=result.result();print(f'Navigation status={response.status}, error_code={response.result.error_code}')
    code=0 if response.status==4 and response.result.error_code==0 else 1
n.destroy_node();rclpy.try_shutdown();raise SystemExit(code)

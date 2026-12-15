#!/usr/bin/env python3
"""Bounded motion test for the isolated 0.31 m synthetic tunnel fixture only."""
import argparse,json,math,os,time
from pathlib import Path
import rclpy
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import Twist,Vector3
from nav_msgs.msg import Odometry
from rosgraph_msgs.msg import Clock

parser=argparse.ArgumentParser(description=__doc__)
parser.add_argument('--profile',choices=('synthetic','arena_beam'),default='synthetic')
args=parser.parse_args()
profiles={
    'synthetic':dict(domain='96',partition='rm_tunnel_isolated',label='synthetic tunnel, 0.31 m ceiling',
                     start_x=-5.2,center_y=-3.4,exit_x=-3.88,lateral=.22,max_yaw=.35,speed=.15),
    'arena_beam':dict(domain='97',partition='rm_arena_tunnel_isolated',label='arena beam, approximately 0.25 m ceiling, tight clearance',
                      start_x=-3.25,center_y=3.5,exit_x=-1.65,lateral=.05,max_yaw=.18,speed=.10)}
profile=profiles[args.profile]
if os.environ.get('ROS_DOMAIN_ID')!=profile['domain'] or os.environ.get('GZ_PARTITION')!=profile['partition']:
    raise SystemExit('Refusing motion outside the isolated test domain and Gazebo partition')

class Probe(Node):
    def __init__(self):
        super().__init__('synthetic_tunnel_motion_probe');self.state=None;self.odom=None;self.clock=None
        self.cmd=self.create_publisher(Twist,'/sim/cmd_vel',10);self.gimbal=self.create_publisher(Vector3,'/sim/gimbal_pose_deg',10)
        self.create_subscription(Vector3,'/sim/gimbal_state_deg',lambda m:self.set('state',m),10)
        self.create_subscription(Odometry,'/sim/ground_truth/odom',lambda m:self.set('odom',m),qos_profile_sensor_data)
        self.create_subscription(Clock,'/clock',lambda m:self.set('clock',m),qos_profile_sensor_data)
    def set(self,key,m):setattr(self,key,(time.monotonic(),m))
    def fresh(self,key):
        v=getattr(self,key);return v[1] if v and time.monotonic()-v[0]<3.0 else None
    def spin_for(self,seconds):
        end=time.monotonic()+seconds
        while time.monotonic()<end:rclpy.spin_once(self,timeout_sec=.05)

rclpy.init();n=Probe();result={'fixture':profile['label'],'status':'aborted','events':[],
    'limitations':['simulation only','self-collision disabled','no contact force measurement','open-loop forward speed with truth-based centering']}
try:
    initial_deadline=time.monotonic()+60
    while time.monotonic()<initial_deadline:
        n.spin_for(.2)
        if n.fresh('odom') is not None and n.fresh('state') is not None and n.fresh('clock') is not None:break
    od=n.fresh('odom');state=n.fresh('state')
    if od is None or state is None or n.fresh('clock') is None:raise RuntimeError('Missing initial feedback after 60 seconds')
    p=od.pose.pose.position
    if abs(p.x-profile['start_x'])>.15 or abs(p.y-profile['center_y'])>.10:raise RuntimeError('Unexpected starting position')
    target=Vector3();target.y=80.0;n.gimbal.publish(target);result['events'].append('fold command sent')
    deadline=time.monotonic()+360;last_print=0
    while time.monotonic()<deadline:
        n.spin_for(.1);state=n.fresh('state');od=n.fresh('odom');clock=n.fresh('clock')
        if state is None or od is None or clock is None:raise RuntimeError('Stale folding feedback')
        if not all(math.isfinite(v) for v in (state.x,state.y,state.z)):raise RuntimeError('Invalid gimbal feedback')
        if state.y>=79.9 and abs(state.x)<1 and abs(state.z)<1:
            previous=state.y;n.spin_for(2);state=n.fresh('state')
            if state is not None and state.y>=79.9 and abs(state.y-previous)<.2:break
        if time.monotonic()-last_print>30:
            print(f'Folding: {state.y:.1f} deg',flush=True);last_print=time.monotonic()
    else:raise RuntimeError('Folding timed out')
    n.spin_for(2);state=n.fresh('state');od=n.fresh('odom')
    if state is None or od is None or state.y<79.9:raise RuntimeError('Fold confirmation lost')
    result['events'].append(f'fold confirmed {state.y:.2f} deg');result['start']=[od.pose.pose.position.x,od.pose.pose.position.y,od.pose.pose.position.z]
    deadline=time.monotonic()+240;last_progress=(time.monotonic(),od.pose.pose.position.x);max_z=0.;min_fold=90.;last_print=0.
    while time.monotonic()<deadline:
        n.spin_for(.08);state=n.fresh('state');od=n.fresh('odom')
        if state is None or od is None or n.fresh('clock') is None:raise RuntimeError('Stale driving feedback')
        p=od.pose.pose.position;q=od.pose.pose.orientation;yaw=math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
        if not all(math.isfinite(v) for v in (p.x,p.y,p.z,yaw,state.y)):raise RuntimeError('Invalid driving feedback')
        max_z=max(max_z,p.z);min_fold=min(min_fold,state.y)
        if state.y<79 or abs(p.y-profile['center_y'])>profile['lateral'] or abs(yaw)>profile['max_yaw'] or p.z>.13:
            raise RuntimeError(f'Test bounds exceeded: x={p.x:.3f}, y={p.y:.3f}, z={p.z:.3f}, yaw={yaw:.3f}, fold={state.y:.2f}')
        if p.x>=profile['exit_x']:
            result.update(status='passed',end=[p.x,p.y,p.z],max_chassis_z=max_z,min_fold_deg=min_fold);break
        if p.x>last_progress[1]+.03:last_progress=(time.monotonic(),p.x)
        if time.monotonic()-last_progress[0]>55:raise RuntimeError('No forward progress')
        if time.monotonic()-last_print>20:
            print(f'Passing: x={p.x:.2f} y={p.y:.2f} yaw={yaw:.2f}',flush=True);last_print=time.monotonic()
        # Proportional world-frame centerline/heading feedback, transformed
        # into the chassis frame; this is a fixture-specific test controller.
        vx=profile['speed'];vy=max(-.12,min(.12,1.2*(profile['center_y']-p.y)))
        command=Twist();command.linear.x=vx*math.cos(yaw)+vy*math.sin(yaw)
        command.linear.y=-vx*math.sin(yaw)+vy*math.cos(yaw)
        command.angular.z=max(-.3,min(.3,-1.2*yaw));n.cmd.publish(command)
    else:raise RuntimeError('Passage timed out')
except (Exception,KeyboardInterrupt,ExternalShutdownException) as exc:
    result['reason']=str(exc)
finally:
    if rclpy.ok():
        for _ in range(5):n.cmd.publish(Twist());n.spin_for(.1)
    path=Path.home()/'rm/sim_maps'/f"{args.profile}_tunnel_test_{time.time_ns()}.json";path.parent.mkdir(parents=True,exist_ok=True)
    path.write_text(json.dumps(result,indent=2)+'\n');print(json.dumps(result),f'report={path}',flush=True)
    n.destroy_node();rclpy.try_shutdown()
if result['status']!='passed':raise SystemExit(1)

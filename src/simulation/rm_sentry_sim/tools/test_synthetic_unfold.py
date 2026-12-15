#!/usr/bin/env python3
"""Verify stop-and-unfold after the isolated synthetic tunnel passage."""
import argparse,json,math,os,time
from pathlib import Path
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import Vector3,Twist
from nav_msgs.msg import Odometry
from rosgraph_msgs.msg import Clock

parser=argparse.ArgumentParser(description=__doc__)
parser.add_argument('--profile',choices=('synthetic','arena_beam'),default='synthetic')
args=parser.parse_args()
profile={'synthetic':('96','rm_tunnel_isolated',-3.90,-3.4,.2,'synthetic tunnel, 0.31 m ceiling'),
         'arena_beam':('97','rm_arena_tunnel_isolated',-1.68,3.5,.05,'arena beam, approximately 0.25 m ceiling')}[args.profile]
if os.environ.get('ROS_DOMAIN_ID')!=profile[0] or os.environ.get('GZ_PARTITION')!=profile[1]:
    raise SystemExit('Refusing operation outside isolated test domain')
class Probe(Node):
    def __init__(self):
        super().__init__('synthetic_tunnel_unfold_probe');self.odom=None;self.state=None;self.clock=None
        self.drive=self.create_publisher(Twist,'/sim/cmd_vel',10)
        self.hold=None
        self.create_timer(.05,self.hold_position)
        self.pub=self.create_publisher(Vector3,'/sim/gimbal_pose_deg',10)
        self.create_subscription(Odometry,'/sim/ground_truth/odom',lambda m:self.set('odom',m),qos_profile_sensor_data)
        self.create_subscription(Vector3,'/sim/gimbal_state_deg',lambda m:self.set('state',m),10)
        self.create_subscription(Clock,'/clock',lambda m:self.set('clock',m),qos_profile_sensor_data)
    def hold_position(self):
        od=self.fresh('odom')
        cmd=Twist()
        if self.hold is not None and od is not None:
            p=od.pose.pose.position;q=od.pose.pose.orientation
            yaw=math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
            if not all(math.isfinite(v) for v in (p.x,p.y,yaw)):return
            vx=max(-.08,min(.08,2*(self.hold[0]-p.x)))
            vy=max(-.08,min(.08,2*(self.hold[1]-p.y)))
            cmd.linear.x=vx*math.cos(yaw)+vy*math.sin(yaw)
            cmd.linear.y=-vx*math.sin(yaw)+vy*math.cos(yaw)
            error=math.atan2(math.sin(self.hold[2]-yaw),math.cos(self.hold[2]-yaw))
            cmd.angular.z=max(-.15,min(.15,2*error))
        self.drive.publish(cmd)
    def set(self,k,m):setattr(self,k,(time.monotonic(),m))
    def fresh(self,k):
        p=getattr(self,k);return p[1] if p and time.monotonic()-p[0]<3 else None
    def spin_for(self,dt):
        end=time.monotonic()+dt
        while time.monotonic()<end:rclpy.spin_once(self,timeout_sec=.05)

rclpy.init();n=Probe();result={'fixture':profile[5],'status':'aborted','limitations':['simulation only','self-collision disabled','no contact force measurement']}
try:
    deadline=time.monotonic()+30
    while time.monotonic()<deadline:
        n.spin_for(.2)
        if n.fresh('odom') is not None and n.fresh('state') is not None and n.fresh('clock') is not None:break
    od=n.fresh('odom');s=n.fresh('state')
    if od is None or s is None or n.fresh('clock') is None:raise RuntimeError('Missing initial feedback')
    wait_fold=time.monotonic()+360
    while s.y<79 and time.monotonic()<wait_fold:
        n.spin_for(.2);s=n.fresh('state');od=n.fresh('odom')
        if s is None or od is None:raise RuntimeError('Stale feedback waiting for fold')
    p=od.pose.pose.position;start=(p.x,p.y,p.z)
    if p.x < profile[2] or abs(p.y-profile[3])>profile[4] or s.y<79:raise RuntimeError('Vehicle not confirmed beyond fixture or not folded')
    n.spin_for(4);od=n.fresh('odom')
    if od is None:raise RuntimeError('Stale stop feedback')
    p=od.pose.pose.position
    if math.hypot(p.x-start[0],p.y-start[1])>.01:raise RuntimeError('Vehicle has not stopped')
    q=od.pose.pose.orientation
    n.hold=(p.x,p.y,math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z)))
    result['position_hold']='Gazebo truth feedback, bounded correction'
    command=Vector3();n.pub.publish(command);result['start']=[p.x,p.y,p.z]
    deadline=time.monotonic()+360;last_print=0
    while time.monotonic()<deadline:
        n.spin_for(.1);od=n.fresh('odom');s=n.fresh('state')
        if od is None or s is None or n.fresh('clock') is None:raise RuntimeError('Stale feedback during unfolding')
        p=od.pose.pose.position
        if not all(math.isfinite(v) for v in (p.x,p.y,p.z,s.x,s.y,s.z)):raise RuntimeError('Invalid feedback')
        if p.x < profile[2] or math.hypot(p.x-start[0],p.y-start[1])>.03:
            raise RuntimeError(f'Vehicle moved or returned under roof: x={p.x:.4f}, y={p.y:.4f}, fold={s.y:.2f}, displacement={math.hypot(p.x-start[0],p.y-start[1]):.4f}')
        if abs(s.y)<=1 and abs(s.x)<=1 and abs(s.z)<=1:
            previous=s.y;n.spin_for(2);s=n.fresh('state')
            if s and abs(s.y)<=1 and abs(s.y-previous)<.2:
                result.update(status='passed',fold_deg=s.y,end=[p.x,p.y,p.z]);break
        if time.monotonic()-last_print>30:print(f'Unfolding: {s.y:.1f} deg',flush=True);last_print=time.monotonic()
    else:raise RuntimeError('Unfolding timed out')
except (Exception,KeyboardInterrupt) as exc:
    result['reason']=str(exc)
    # Replace a previously issued unfold target with the last fresh measured
    # position. This is a test-only hold, not a physical safety interlock.
    s=n.fresh('state')
    if s is not None and all(math.isfinite(v) for v in (s.x,s.y,s.z)):
        n.pub.publish(s);n.spin_for(.5);result['hold_command_sent']=True
finally:
    n.hold=None
    if rclpy.ok():
        n.drive.publish(Twist());n.spin_for(.2)
    path=Path.home()/'rm/sim_maps'/f'{args.profile}_tunnel_unfold_{time.time_ns()}.json'
    path.parent.mkdir(parents=True,exist_ok=True);path.write_text(json.dumps(result,indent=2)+'\n')
    print(json.dumps(result),f'report={path}',flush=True);n.destroy_node();rclpy.try_shutdown()
if result['status']!='passed':raise SystemExit(1)

#!/usr/bin/env python3
"""Isolated simplified-robot FSM test, truth guidance, user assumed 80-degree passage."""
import os,json,time,math,subprocess
from pathlib import Path
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import Twist,Vector3
from nav_msgs.msg import Odometry
from rm_sentry_control.safety import TunnelFSM
from sentry_interfaces.msg import TacticalState,TacticalIntent,SafetyStatus,LocalizationStatus
if os.getenv('ROS_DOMAIN_ID')!='97':raise SystemExit('Requires isolated domain 97')
rclpy.init();n=Node('moving_tunnel_verification');odom=None;angle=None

def on_odom(m):
 global odom
 odom=(time.monotonic(),m)
def on_angle(m):
 global angle
 angle=(time.monotonic(),m)
n.create_subscription(Odometry,'/sim/ground_truth/odom',on_odom,qos_profile_sensor_data);n.create_subscription(Vector3,'/sim/gimbal_state_deg',on_angle,10)
cmd=n.create_publisher(Twist,'/sim/cmd_vel',10);gimbal=n.create_publisher(Vector3,'/sim/gimbal_pose_deg',10)
intent=None
def on_intent(m):
 global intent
 intent=m
n.create_subscription(TacticalIntent,'tactical/intent',on_intent,10)
sp=n.create_publisher(TacticalState,'tactical/state',10);hp=n.create_publisher(SafetyStatus,'safety/status',10);lp=n.create_publisher(LocalizationStatus,'localization/status',10)
tree=subprocess.Popen([str(Path('install/sentry_decision/lib/sentry_decision/tactical_tree').resolve()),'--ros-args','-p','use_sim_time:=true'])
f=TunnelFSM(timeout=60,moving_fold=True);states=[];requested=False;last=None;velocity=0.;events=[]
r={'status':'failed','scope':'Actual repository FSM, simplified Gazebo, truth-guided fixed route, user-assumed 80 degree clearance; not Nav2 tunnel planning'}
try:
 deadline=time.monotonic()+120
 while time.monotonic()<deadline:
  rclpy.spin_once(n,timeout_sec=.03)
  if not odom or not angle:continue
  if time.monotonic()-odom[0]>2 or time.monotonic()-angle[0]>2:raise RuntimeError('stale feedback')
  m=odom[1];p=m.pose.pose.position;q=m.pose.pose.orientation;a=angle[1]
  t=m.header.stamp.sec+m.header.stamp.nanosec*1e-9
  if last and t>last[0]:velocity=math.hypot(p.x-last[1],p.y-last[2])/(t-last[0])
  last=(t,p.x,p.y)
  if abs(p.y-3.5)>.12 or not -3.45<p.x<-1.45:raise RuntimeError('route bounds')
  yaw=math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
  folded=abs(a.y-80)<1;unfolded=abs(a.y)<1
  state=f.step(time.monotonic(),True,bool(intent and intent.task=='TUNNEL_APPROACH' and not requested),abs(yaw)<.12,velocity<.02,folded,unfolded,True,p.x>=-1.65,True,0,reset=not requested,entry_safe=p.x<-2.98)
  stamp=m.header.stamp
  ts=TacticalState();ts.header.stamp=stamp;ts.source_version=1;ts.valid=True;ts.match_active=True;ts.alive=True;ts.hp_ratio=1.;ts.ammo_remaining=100;ts.tunnel_required=True;ts.tunnel_route_confirmed=True;sp.publish(ts)
  ss=SafetyStatus();ss.header.stamp=stamp;ss.source_version=1;ss.state=state;ss.motion_permitted=f.motion_permitted;hp.publish(ss)
  ls=LocalizationStatus();ls.header.stamp=stamp;ls.source_version=1;ls.tracking_ok=True;lp.publish(ls)
  if state=='APPROACH_TUNNEL':requested=True
  if not states or states[-1]!=state:
   states.append(state);events.append(dict(state=state,x=p.x,velocity=velocity,angle=a.y));print(events[-1],flush=True)
  if state=='SAFE_STOP' and requested:raise RuntimeError('FSM stopped')
  if f.fold_requested:gimbal.publish(Vector3(y=80.))
  if f.unfold_requested:gimbal.publish(Vector3())
  v=Twist()
  if f.motion_permitted and requested and p.x<-1.65:
   speed=.12 if state in ('APPROACH_TUNNEL','ALIGN','FOLD_WHILE_MOVING') else .5
   vy=max(-.1,min(.1,2*(3.5-p.y)))
   v.linear.x=speed*math.cos(yaw)+vy*math.sin(yaw);v.linear.y=-speed*math.sin(yaw)+vy*math.cos(yaw);v.angular.z=max(-.2,min(.2,-2*yaw))
  cmd.publish(v)
  if requested and state=='NORMAL' and 'VERIFY_READY' in states:
   r.update(status='passed',end=[p.x,p.y],fold_angle=a.y);break
 else:raise RuntimeError('timeout')
except Exception as e:r['reason']=str(e)
finally:
 cmd.publish(Twist());tree.terminate();tree.wait(timeout=10);r.update(states=states,events=events,tactical_trigger='TUNNEL_APPROACH from real tactical_tree');path=Path('sim_maps')/f'moving_tunnel_{time.time_ns()}.json';path.write_text(json.dumps(r,indent=2));print(json.dumps(r),path);n.destroy_node();rclpy.try_shutdown()
if r['status']!='passed':raise SystemExit(1)

#!/usr/bin/env python3
"""Exercise the repository safety FSM in the isolated known-empty fixture.

SIMULATION ONLY: truth pose supplies synthetic localization and health inputs;
clearance is based on a known static fixture, not live obstacle detection.
"""
import json,math,os,time
from pathlib import Path
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import Twist,Vector3
from nav_msgs.msg import Odometry
from rosgraph_msgs.msg import Clock
from std_msgs.msg import Bool
from std_srvs.srv import Trigger
from sentry_interfaces.msg import LocalizationStatus,ChassisHealth,SafetyStatus,TunnelState

if os.environ.get('ROS_DOMAIN_ID')!='96' or os.environ.get('GZ_PARTITION')!='rm_tunnel_isolated':
    raise SystemExit('Refusing operation outside isolated synthetic test domain')

class FixtureMission(Node):
    def __init__(self):
        super().__init__('synthetic_tunnel_fsm_test');self.odom=None;self.gimbal=None;self.clock=None;self.safety=None;self.mechanics=None
        self.pub_cmd=self.create_publisher(Twist,'/sim/cmd_vel',10)
        self.loc=self.create_publisher(LocalizationStatus,'/localization/status',10);self.health=self.create_publisher(ChassisHealth,'/chassis/health',10)
        self.estop=self.create_publisher(Bool,'/safety/estop',10);self.request=self.create_publisher(Bool,'/tunnel/request',10)
        self.aligned=self.create_publisher(Bool,'/tunnel/aligned',10);self.exit_seen=self.create_publisher(Bool,'/tunnel/exit_seen',10)
        self.interlock=self.create_publisher(Bool,'/sim/tunnel_interlock_ok',10);self.clear=self.create_publisher(Bool,'/sim/tunnel_passage_clear',10)
        self.reset=self.create_client(Trigger,'/safety/reset');self.last_reset=0.;self.requested=False;self.states=[]
        self.create_subscription(Odometry,'/sim/nav_odom',lambda m:self.set('odom',m),qos_profile_sensor_data)
        self.create_subscription(Vector3,'/sim/gimbal_state_deg',lambda m:self.set('gimbal',m),10)
        self.create_subscription(Clock,'/clock',lambda m:self.set('clock',m),qos_profile_sensor_data)
        self.create_subscription(SafetyStatus,'/safety/status',self.on_safety,10)
        self.create_subscription(TunnelState,'/sentry/tunnel_state',lambda m:self.set('mechanics',m),10)
    def set(self,k,m):setattr(self,k,(time.monotonic(),m))
    def on_safety(self,m):
        self.set('safety',m)
        if m.state=='APPROACH_TUNNEL':self.requested=True
        if not self.states or self.states[-1]!=m.state:
            self.states.append(m.state)
            g=self.fresh('gimbal');o=self.fresh('odom');f=self.fresh('mechanics')
            print('FSM:',m.state,'reason:',m.reason,
                  'gimbal:',(g.x,g.y,g.z) if g else None,
                  'mechanics:',(f.folded,f.unfolded,f.interlock_ok,f.passage_clear,f.fault_code) if f else None,
                  'odom_fresh:',bool(o),flush=True)
    def fresh(self,k,age=2.):
        v=getattr(self,k);return v[1] if v and time.monotonic()-v[0]<age else None
    @staticmethod
    def flag(pub,value):
        m=Bool();m.data=bool(value);pub.publish(m)
    def spin_for(self,dt):
        end=time.monotonic()+dt
        while time.monotonic()<end:rclpy.spin_once(self,timeout_sec=.03)

rclpy.init();n=FixtureMission();report={'fixture':'isolated 0.31m known-empty tunnel','status':'aborted',
    'limitations':['synthetic truth localization and synthetic health, not real safety','no dynamic obstacle detection','self-collision disabled'],'states':[]}
try:
    deadline=time.monotonic()+40
    while time.monotonic()<deadline:
        n.spin_for(.1)
        if n.fresh('odom') and n.fresh('gimbal') and n.fresh('clock'):break
    od=n.fresh('odom');g=n.fresh('gimbal');clock=n.fresh('clock')
    if od is None or g is None or clock is None:raise RuntimeError('Missing initial simulation feedback')
    p=od.pose.pose.position
    if not(-5.35<p.x<-5.05 and -3.5<p.y<-3.3 and abs(g.y)<1):raise RuntimeError('Unexpected initial pose or gimbal not unfolded')
    report['start']=[p.x,p.y,p.z];deadline=time.monotonic()+600;last_print=0
    while time.monotonic()<deadline:
        n.spin_for(.08);od=n.fresh('odom');g=n.fresh('gimbal');clock=n.fresh('clock');s=n.fresh('safety');mech=n.fresh('mechanics')
        if od is None or g is None or clock is None:raise RuntimeError('Simulation feedback stale')
        p=od.pose.pose.position;q=od.pose.pose.orientation;v=od.twist.twist
        yaw=math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
        if not all(math.isfinite(x) for x in (p.x,p.y,p.z,yaw,g.x,g.y,g.z,v.linear.x,v.linear.y,v.angular.z)):raise RuntimeError('Nonfinite simulation feedback')
        in_bounds=(-5.35<=p.x<=-3.80 and abs(p.y+3.4)<=.15 and abs(yaw)<=.30 and p.z<=.08)
        interlock=in_bounds and abs(g.x)<=4 and abs(g.z)<=1
        # Static fixture assumptions only; no claim about unobserved obstacles.
        clearance=in_bounds and (.31-(p.z+.19835)>=.03)
        stamp=clock.clock
        loc=LocalizationStatus();loc.header.stamp=stamp;loc.source_version=1;loc.tracking_ok=in_bounds;loc.quality=-1.;loc.reason='synthetic Gazebo truth fixture';n.loc.publish(loc)
        health=ChassisHealth();health.header.stamp=stamp;health.source_version=1;health.valid=in_bounds;health.attitude_ok=in_bounds;n.health.publish(health)
        n.flag(n.estop,False);n.flag(n.interlock,interlock);n.flag(n.clear,clearance)
        n.flag(n.aligned,abs(p.y+3.4)<.08 and abs(yaw)<.12);n.flag(n.exit_seen,p.x>=-3.88)
        if s and (not n.states or n.states[-1]!=s.state):
            n.states.append(s.state);print('FSM:',s.state,flush=True)
        if s and s.state=='APPROACH_TUNNEL':n.requested=True
        n.flag(n.request,bool(s and s.state=='NORMAL' and not n.requested))
        if s and s.state=='SAFE_STOP' and mech and mech.unfolded and interlock and clearance and not n.requested and time.monotonic()-n.last_reset>2 and n.reset.service_is_ready():
            n.reset.call_async(Trigger.Request());n.last_reset=time.monotonic()
        if n.requested and s and s.state=='SAFE_STOP':raise RuntimeError('Supervisor entered SAFE_STOP')
        if s and s.state=='PASS_TUNNEL' and p.x < -3.88 and mech and mech.folded:
            vx=.15;vy=max(-.12,min(.12,1.2*(-3.4-p.y)));cmd=Twist()
            cmd.linear.x=vx*math.cos(yaw)+vy*math.sin(yaw);cmd.linear.y=-vx*math.sin(yaw)+vy*math.cos(yaw)
            cmd.angular.z=max(-.3,min(.3,-1.2*yaw));n.pub_cmd.publish(cmd)
        elif s and s.motion_permitted and s.state in ('APPROACH_TUNNEL','ALIGN') and (abs(p.y+3.4)>=.06 or abs(yaw)>=.10):
            # Align in the known-empty test staging area before folding.
            vx=max(-.08,min(.08,1.0*(-5.2-p.x)));vy=max(-.08,min(.08,1.0*(-3.4-p.y)))
            cmd=Twist();cmd.linear.x=vx*math.cos(yaw)+vy*math.sin(yaw)
            cmd.linear.y=-vx*math.sin(yaw)+vy*math.cos(yaw)
            cmd.angular.z=max(-.25,min(.25,-1.2*yaw));n.pub_cmd.publish(cmd)
        else:n.pub_cmd.publish(Twist())
        if n.requested and s and s.state=='NORMAL' and 'VERIFY_READY' in n.states:
            report.update(status='passed',end=[p.x,p.y,p.z],fold_deg=g.y);break
        if time.monotonic()-last_print>30:
            print(f'pose x={p.x:.2f} y={p.y:.2f} fold={g.y:.1f}',flush=True);last_print=time.monotonic()
    else:raise RuntimeError('Fixture mission timed out')
except (Exception,KeyboardInterrupt) as exc:report['reason']=str(exc)
finally:
    report['states']=n.states
    if rclpy.ok():
        for _ in range(5):n.pub_cmd.publish(Twist());n.spin_for(.1)
    path=Path.home()/'rm/sim_maps'/f'synthetic_tunnel_fsm_{time.time_ns()}.json';path.parent.mkdir(parents=True,exist_ok=True)
    path.write_text(json.dumps(report,indent=2)+'\n');print(json.dumps(report),f'report={path}',flush=True)
    n.destroy_node();rclpy.try_shutdown()
if report['status']!='passed':raise SystemExit(1)

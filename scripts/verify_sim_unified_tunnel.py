#!/usr/bin/env python3
"""Isolated unified tactical->Nav2->detected tunnel->Nav2 resume verification.

Requires the simplified Gazebo arena and the navigation stack in the isolated
ROS domain/partition. The probe starts the real tactical tree, safety
supervisor, simulation gimbal adapter and velocity gate itself. Referee,
health, localization and interlock/clearance observations are synthetic
simulation-test inputs; geometry for the passage comes from the live
/sim/tunnel_candidates detector and the safety FSM/gimbal message chain is real.
"""
import json,math,os,subprocess,sys,time
from pathlib import Path

ros_domain_id=os.environ.get('ROS_DOMAIN_ID','')
gz_partition=os.environ.get('GZ_PARTITION','')
if os.environ.get('RM_UNIFIED_TUNNEL_ISOLATED')=='1':
    if not (ros_domain_id.isdigit() and int(ros_domain_id)!=0
            and gz_partition.startswith('rm_arena_tunnel_isolated')):
        raise SystemExit('Unified tunnel repeat isolation requires a non-zero ROS_DOMAIN_ID and an '
                         'rm_arena_tunnel_isolated* GZ_PARTITION')
elif ros_domain_id!='97' or gz_partition!='rm_arena_tunnel_isolated':
    raise SystemExit('Unified tunnel test requires ROS_DOMAIN_ID=97 and GZ_PARTITION=rm_arena_tunnel_isolated')

REPO=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(REPO/'src/simulation/rm_sentry_sim/scripts'))
import rclpy
from rclpy.node import Node
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import Twist,Vector3
from nav_msgs.msg import Odometry
from std_msgs.msg import Bool,String
from std_srvs.srv import Trigger
from lifecycle_msgs.srv import GetState
from sentry_interfaces.msg import (TacticalState,TacticalIntent,SafetyStatus,
    LocalizationStatus,ChassisHealth,TunnelState)
from unified_tunnel_navigation import UnifiedTunnelNavigation

ROUTES={
    'TUNNEL_APPROACH':[-4.40,3.15,0.0,-4.40,3.45,0.0,-3.70,3.45,0.0],
    # Resume into open space beyond the tunnel. The old 0/3.45 goal sat only
    # ~0.5 m from the arena wall, inside the 0.6 m inflation radius; MPPI could
    # hover around the high-cost goal and fail to satisfy the 0.15 m tolerance.
    'PATROL':[0.5,2.5,0.0],
}
GOAL_TIMEOUT=120.0

support=[]
def spawn(command):
    if not Path(command[0]).exists() and command[0].startswith('/'):
        raise RuntimeError(f'Missing executable {command[0]}')
    process=subprocess.Popen(command)
    support.append(process)
    return process

routes_json=json.dumps(ROUTES)
rclpy.init(args=['--ros-args','-p','use_sim_time:=true',
    '-p','routes_json:='+"'"+routes_json+"'",
    '-p',f'max_retries:=0','-p',f'goal_timeout:={GOAL_TIMEOUT}',
    '-p','assume_passable_at_80:=true','-p','candidate_timeout_s:=25.0'])
navigation=UnifiedTunnelNavigation()
# rclpy global parameter arguments have proven inconsistent for inherited
# Patrol parameters in this ROS 2 Jazzy environment; enforce the test routing
# limits explicitly so a failed goal cannot silently retry or wait 60 s.
navigation.timeout=GOAL_TIMEOUT
navigation.max_retries=0
source=Node('unified_tunnel_test_inputs')
lifecycle_clients={name:source.create_client(GetState,f'/{name}/get_state')
    for name in ('controller_server','planner_server','bt_navigator')}
lifecycle_pending={};lifecycle_active={}
executor=SingleThreadedExecutor();executor.add_node(navigation);executor.add_node(source)

state=TacticalState();state.source_version=1;state.valid=True;state.match_active=True;state.alive=True
state.hp_ratio=1.;state.ammo_remaining=100;state.tunnel_required=True;state.tunnel_route_confirmed=True
safe=LocalizationStatus();safe.source_version=1;safe.tracking_ok=True;safe.quality=-1.;safe.relocalizing=False
safe.reason='synthetic truth fixture for unified tunnel test'
health=ChassisHealth();health.source_version=1;health.valid=True;health.attitude_ok=True
pubs={}
pubs['state']=source.create_publisher(TacticalState,'/tactical/state',10)
pubs['loc']=source.create_publisher(LocalizationStatus,'/localization/status',10)
pubs['health']=source.create_publisher(ChassisHealth,'/chassis/health',10)
pubs['estop']=source.create_publisher(Bool,'/safety/estop',10)
pubs['interlock']=source.create_publisher(Bool,'/sim/tunnel_interlock_ok',10)
pubs['clearance']=source.create_publisher(Bool,'/sim/tunnel_passage_clear',10)
reset_client=source.create_client(Trigger,'/safety/reset')

latest={};poses=[];intents=[];safety_transitions=[];last_safety_state=None;last_phase=None
velocity=None;gimbal=None;mechanics=None;clock=None;truth_stamp=None;last_publish=0.
last_reason=None;max_speed_mps=0.

def set_latest(key,msg):
    latest[key]=(time.monotonic(),msg)

def on_truth(m):
    global truth_stamp
    p=m.pose.pose.position;q=m.pose.pose.orientation
    poses.append([p.x,p.y])
    truth_stamp=m.header.stamp.sec+m.header.stamp.nanosec*1e-9

def on_safety(m):
    global last_safety_state
    set_latest('safety',m)
    if not recording_states:return
    if last_safety_state is not None and m.state==last_safety_state:return
    pose=truth_pose() or [None,None]
    vel=fresh('nav_odom');gim=fresh('gimbal')
    speed=math.hypot(vel.twist.twist.linear.x,vel.twist.twist.linear.y) if vel else None
    safety_transitions.append(dict(state=m.state,at=time.monotonic()-t0,pose=pose,
        speed_mps=speed,angular_abs=abs(vel.twist.twist.angular.z) if vel else None,
        gimbal_y_deg=gim.y if gim else None,fold_requested=m.fold_requested,
        unfold_requested=m.unfold_requested,tunnel_phase=navigation.tunnel_phase,reason=m.reason))
    last_safety_state=m.state

def on_odom(m):
    global max_speed_mps
    set_latest('nav_odom',m)
    v=m.twist.twist.linear
    speed=math.hypot(v.x,v.y)
    if math.isfinite(speed) and speed>max_speed_mps:max_speed_mps=speed

source.create_subscription(Odometry,'/sim/ground_truth/odom',on_truth,qos_profile_sensor_data)
source.create_subscription(Odometry,'/sim/nav_odom',on_odom,10)
source.create_subscription(Vector3,'/sim/gimbal_state_deg',lambda m:set_latest('gimbal',m),10)
source.create_subscription(SafetyStatus,'/safety/status',on_safety,10)
source.create_subscription(TunnelState,'/sentry/tunnel_state',lambda m:set_latest('mechanics',m),10)
source.create_subscription(TacticalIntent,'/tactical/intent',lambda m:intents.append(m.task),10)
source.create_subscription(String,'/sim/tactical_execution',lambda m:set_latest('execution',m),10)

def fresh(key,age=1.5):
    pair=latest.get(key)
    return pair[1] if pair and time.monotonic()-pair[0]<age else None

def truth_pose():
    if not poses:return None
    return poses[-1]

def wrap(a):return math.atan2(math.sin(a),math.cos(a))

def clearance_for_pose():
    plan=navigation.tunnel_plan
    pose=truth_pose()
    if plan is None or pose is None:return False
    ax,ay=plan['axis'];cx,cy=plan['center']
    along=(pose[0]-cx)*ax+(pose[1]-cy)*ay
    exit_along=plan['half_depth_m']+plan.get('exit_standoff_m',plan['standoff_m'])
    # Synthetic observed exit clearance only near the planned far exit staging
    # point. The forward approach/fold/pass assumption is owned by the explicit
    # adapter parameter assume_passable_at_80, not by this test input.
    return bool(along>exit_along-0.25)

def publish_inputs(now):
    global last_publish
    if now-last_publish<.05:return
    last_publish=now
    stamp=source.get_clock().now().to_msg()
    state.header.stamp=stamp;pubs['state'].publish(state)
    safe.header.stamp=stamp;pubs['loc'].publish(safe)
    health.header.stamp=stamp;pubs['health'].publish(health)
    for key,value in (('estop',False),('interlock',True),('clearance',clearance_for_pose())):
        m=Bool();m.data=bool(value);pubs[key].publish(m)

def spin(seconds,publish=True):
    end=time.monotonic()+seconds
    while time.monotonic()<end:
        now=time.monotonic()
        if publish:publish_inputs(now)
        executor.spin_once(timeout_sec=.02)

def lifecycle_ready():
    for name,client in lifecycle_clients.items():
        if lifecycle_active.get(name):continue
        if name not in lifecycle_pending:
            if client.service_is_ready():lifecycle_pending[name]=client.call_async(GetState.Request())
        else:
            future=lifecycle_pending[name]
            if future.done():
                try:
                    if future.result().current_state.id==3:lifecycle_active[name]=True
                except Exception:pass
                lifecycle_pending.pop(name,None)
    return all(lifecycle_active.get(name) for name in lifecycle_clients)

navigation_report={'scope':'Real tactical tree + real safety_supervisor + real tunnel FSM/gimbal adapter message chain + Nav2 approach/resume + detected passage plan in simplified Gazebo; synthetic referee/health/localization/interlock/clearance inputs; user-assumed 80 degree passage; no physical clearance or real firing',
                  'status':'failed',
                  'clearance_policy':'exit-only synthetic clearance near planned far exit; forward passage uses adapter assume_passable_at_80',
                  'ros_domain_id':ros_domain_id,'gz_partition':gz_partition}

reset_sent=False;reset_at=None;tunnel_started=False;resumed=False;start_pose=None
recording_states=False
t0=time.monotonic()
try:
    tree=spawn([str(REPO/'install/sentry_decision/lib/sentry_decision/tactical_tree'),'--ros-args','-p','use_sim_time:=true'])
    safety=spawn([str(REPO/'install/rm_sentry_control/lib/rm_sentry_control/safety_supervisor'),'--ros-args',
        '-r','chassis/feedback:=/sim/nav_odom','-p','use_sim_time:=true','-p','stage_timeout:=600.0','-p','moving_fold:=true'])
    adapter=spawn([sys.executable,str(REPO/'install/rm_sentry_sim/lib/rm_sentry_sim/tunnel_gimbal_adapter.py'),'--ros-args',
        '-r','/sim/tunnel_mechanics:=/sentry/tunnel_state','-p','use_sim_time:=true','-p','assume_passable_at_80:=true',
        '-p','fold_deg:=80.0','-p','tolerance_deg:=1.0'])
    gate=spawn([sys.executable,str(REPO/'src/simulation/rm_sentry_sim/scripts/sim_navigation_gate.py'),'--ros-args',
        '-p','max_seconds:=600.0','-p','max_distance:=15.0'])
    # Wait for scene/navigation/support readiness.
    ready_end=time.monotonic()+90
    while time.monotonic()<ready_end:
        spin(.1)
        if (fresh('safety') is not None and fresh('mechanics') is not None and fresh('gimbal') is not None
                and poses and navigation.get_clock().now().nanoseconds>0 and source.count_publishers('/sim/cmd_vel')>=1
                and navigation._robot_pose() is not None
                and navigation.client.server_is_ready() and lifecycle_ready()):
            break
    else:raise RuntimeError('Simulation/support inputs did not become ready; lifecycle='+str(lifecycle_active))
    pose0=truth_pose();start_pose=pose0;navigation_report['start']=pose0
    # Reset the real safety supervisor from its startup SAFE_STOP once unfolded feedback is stable.
    reset_end=time.monotonic()+25
    while time.monotonic()<reset_end:
        spin(.1)
        safety_msg=fresh('safety');mech=fresh('mechanics')
        if safety_msg and safety_msg.state=='NORMAL':break
        if safety_msg and safety_msg.state=='SAFE_STOP' and mech and mech.unfolded and reset_client.service_is_ready():
            if not reset_sent:
                reset_client.call_async(Trigger.Request());reset_sent=True;reset_at=time.monotonic()
            elif reset_at and time.monotonic()-reset_at>3:
                reset_sent=False;reset_at=None
    else:raise RuntimeError('Safety supervisor did not reach NORMAL after reset')
    safety_msg=fresh('safety');navigation_report['safety_after_reset']=safety_msg.state if safety_msg else None
    recording_states=True;last_safety_state=None
    # Record states and wait for the unified tunnel mission to finish.
    deadline=time.monotonic()+260
    while time.monotonic()<deadline:
        spin(.05)
        now=time.monotonic()-t0
        safety_msg=fresh('safety');gim=fresh('gimbal');mech=fresh('mechanics');vel=fresh('nav_odom')
        if safety_msg:
            if reset_sent and safety_msg.state=='SAFE_STOP' and time.monotonic()-reset_at>2:
                raise RuntimeError('Safety supervisor returned to SAFE_STOP during unified mission: '+safety_msg.reason)
        if navigation.tunnel_phase!=last_phase:
            last_phase=navigation.tunnel_phase
        if navigation.tunnel_phase in ('APPROACH','ENTER','PASSAGE','UNFOLD','DONE') and not tunnel_started:
            tunnel_started=True;navigation_report['tunnel_started_at_s']=now
        if navigation.tunnel_phase=='FAILED':
            reason=next((e.get('reason') for e in reversed(navigation.tunnel_events) if e.get('event')=='tunnel_aborted'),'unknown')
            raise RuntimeError('Unified tunnel executor failed: '+str(reason))
        if navigation.tunnel_phase=='DONE':
            navigation_report['tunnel_completion_at_s']=now
            state.tunnel_required=False
            break
    else:raise RuntimeError('Timed out waiting for unified tunnel completion')
    # Now the tactical tree should resume PATROL and Nav2 should reach the configured route.
    resume_deadline=time.monotonic()+80
    while time.monotonic()<resume_deadline:
        spin(.05)
        if navigation.task=='PATROL' and navigation.index==1 and not navigation.active and not navigation.pending and navigation.goal_handle is None and (navigation.cancel_future is None or navigation.cancel_future.done()):
            resumed=True;break
    if not resumed:raise RuntimeError('Tactical navigation did not resume PATROL after tunnel')
    # Basic postconditions before reporting success.
    states=[t['state'] for t in safety_transitions]
    required=['APPROACH_TUNNEL','ALIGN','FOLD_WHILE_MOVING','PASS_TUNNEL','EXIT_AND_UNFOLD','VERIFY_READY','NORMAL']
    navigation_report['safety_states']=states
    navigation_report['plan']=navigation.tunnel_plan
    for required_state in required:
        if required_state not in states:
            raise RuntimeError('Expected safety state missing: '+required_state)
    if not navigation.tunnel_events:
        raise RuntimeError('No tunnel executor events recorded')
    fold_entry=next((t for t in safety_transitions if t['state']=='FOLD_WHILE_MOVING'),None)
    if fold_entry and fold_entry['speed_mps'] is not None and fold_entry['speed_mps']<=0.0:
        raise RuntimeError('FOLD_WHILE_MOVING entered without motion')
    pass_entry=next((t for t in safety_transitions if t['state']=='PASS_TUNNEL'),None)
    if pass_entry and pass_entry['gimbal_y_deg'] is not None and abs(pass_entry['gimbal_y_deg']-80.)>1.5:
        raise RuntimeError('PASS_TUNNEL entered without confirmed 80 degree fold')
    plan=navigation.tunnel_plan
    final_pose=truth_pose()
    if plan:
        center=plan['center'];axis=plan['axis']
        if math.hypot(center[0]+2.5,center[1]-3.45)>0.60 or abs(axis[0])<0.9:
            raise RuntimeError(f'Selected candidate does not match the arena beam tunnel: center={center} axis={axis}')
    if plan and final_pose:
        ax,ay=plan['axis'];cx,cy=plan['center']
        final_along=(final_pose[0]-cx)*ax+(final_pose[1]-cy)*ay
        if final_along<=plan['half_depth_m']:
            raise RuntimeError('Final truth pose is not beyond the tunnel exit edge')
    safety_msg=fresh('safety')
    if not safety_msg or safety_msg.state!='NORMAL':
        raise RuntimeError('Safety supervisor not NORMAL after resumed patrol')
    navigation_report.update(status='passed',fallback_trigger_seen='TUNNEL_APPROACH' in intents,
        tunnel_events=navigation.tunnel_events,execution_events=navigation.events,
        safety_transitions=safety_transitions,fold_entry=fold_entry,pass_entry=pass_entry,
        resumed_patrol=True,resumed_goal=navigation.points,
        path_length_m=sum(math.dist(a,b) for a,b in zip(poses,poses[1:])),
        end=final_pose,plan=navigation.tunnel_plan,requested_route=ROUTES,
        intents_tail=intents[-20:],reset_sent=reset_sent,
        goal_timeout=navigation.timeout,max_retries=navigation.max_retries,
        max_speed_mps=max_speed_mps,
        duration_s=time.monotonic()-t0)
except Exception as exc:
    navigation_report['reason']=f'{type(exc).__name__}: {exc}'
    navigation_report['safety_states']=[t['state'] for t in safety_transitions]
    navigation_report['tunnel_events']=navigation.tunnel_events
    navigation_report['plan']=navigation.tunnel_plan
    navigation_report['safety_transitions']=safety_transitions
    navigation_report['intents_tail']=intents[-20:]
finally:
    try:navigation._publish_cmd()
    except Exception:pass
    navigation_report.update(tunnel_phase=navigation.tunnel_phase,
        tunnel_plan_rejections=navigation.tunnel_plan_rejections,
        tunnel_plan_diagnostics=navigation.tunnel_plan_diagnostics,
        start=start_pose,
        path_length_m=sum(math.dist(a,b) for a,b in zip(poses,poses[1:])),
        end=truth_pose(),max_speed_mps=max_speed_mps,duration_s=time.monotonic()-t0)
    path=Path('sim_maps')/f'unified_tunnel_{time.time_ns()}.json'
    path.write_text(json.dumps(navigation_report,indent=2))
    print(json.dumps({k:v for k,v in navigation_report.items() if k not in ('plan','safety_transitions','tunnel_events','execution_events')},indent=2))
    print('report',path)
    try:navigation.stop()
    except Exception:pass
    for process in support:
        try:process.terminate()
        except Exception:pass
    for process in support:
        try:process.wait(timeout=5)
        except Exception:
            try:process.kill()
            except Exception:pass
    executor.shutdown();navigation.destroy_node();source.destroy_node();rclpy.try_shutdown()
if navigation_report.get('status')!='passed':raise SystemExit(1)

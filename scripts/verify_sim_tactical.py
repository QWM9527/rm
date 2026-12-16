#!/usr/bin/env python3
"""Synthetic tactical inputs exercising the real tree and Nav2 in Gazebo."""
import json,time,subprocess,sys
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'src/simulation/rm_sentry_sim/scripts'))
import rclpy
from rclpy.node import Node
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import qos_profile_sensor_data
from nav_msgs.msg import Odometry
from sentry_interfaces.msg import TacticalState,TacticalIntent,SafetyStatus,LocalizationStatus
from tactical_navigation import TacticalNavigation
routes={'PATROL':[-3.3,-2.,0.],'DEFEND':[-3.8,-1.5,0.],'RESUPPLY':[-3.4,-2.,0.],'RETREAT':[-4.,-2.,0.]}
routes['STRATEGY_GOAL']=list(routes['PATROL'])
rclpy.init(args=['--ros-args','-p','use_sim_time:=true','-p','routes_json:='+"'"+json.dumps(routes)+"'",'-p','max_retries:=0'])
n=TacticalNavigation();source=Node('simulated_tactical_inputs');ex=SingleThreadedExecutor();ex.add_node(n);ex.add_node(source)
state=TacticalState();state.source_version=1;state.valid=True;state.match_active=True;state.alive=True;state.hp_ratio=1.;state.ammo_remaining=100
safe=SafetyStatus();safe.source_version=1;safe.state='NORMAL';safe.motion_permitted=True
loc=LocalizationStatus();loc.source_version=1;loc.tracking_ok=True
pubs=[source.create_publisher(c,t,10) for c,t in [(TacticalState,'tactical/state'),(SafetyStatus,'safety/status'),(LocalizationStatus,'localization/status')]]
poses=[];intents=[];events=[]
source.create_subscription(Odometry,'/sim/ground_truth/odom',lambda m:poses.append([m.pose.pose.position.x,m.pose.pose.position.y]),qos_profile_sensor_data)
source.create_subscription(TacticalIntent,'tactical/intent',lambda m:intents.append(m.task),10)
proc=subprocess.Popen([str(Path('install/sentry_decision/lib/sentry_decision/tactical_tree').resolve()),'--ros-args','-p','use_sim_time:=true'])
last=0.
def spin(seconds,publish=True):
    global last
    end=time.monotonic()+seconds
    while time.monotonic()<end:
        if publish and time.monotonic()-last>.05:
            for pub,msg in zip(pubs,[state,safe,loc]):msg.header.stamp=source.get_clock().now().to_msg();pub.publish(msg)
            last=time.monotonic()
        ex.spin_once(timeout_sec=.02)
def wait(task,complete=False):
    end=time.monotonic()+70
    while time.monotonic()<end:
        spin(.1)
        if intents and intents[-1]==task and (not complete or (n.task==task and n.index==1 and not n.active)):
            events.append(dict(task=task,pose=poses[-1] if poses else None,completed=complete));return
    raise RuntimeError('Timeout '+task)
report={'scope':'Real tactical tree + Nav2; synthetic referee/health/localization flags; Gazebo truth pose; no real firing','status':'failed'}
try:
    spin(4);wait('PATROL',True)
    state.base_threat=True;wait('DEFEND',True)
    state.hp_ratio=.2;state.supply_available=True;wait('RESUPPLY',True)
    state.at_supply=True;wait('SUPPLY_WAIT')
    state.hp_ratio=.9;state.ammo_remaining=100;state.base_threat=False;wait('PATROL',True)
    state.tunnel_required=True;wait('HOLD_TUNNEL')
    state.tunnel_required=False;loc.tracking_ok=False;wait('RELOCALIZE')
    spin(1,publish=False)
    assert intents[-1]=='SAFE_STOP' and not n.active
    report['status']='passed'
except Exception as e:report['reason']=str(e)
finally:
    n.stop();report.update(events=events,execution_events=n.events,start=poses[0] if poses else None,end=poses[-1] if poses else None)
    p=Path('sim_maps')/f'tactical_navigation_{time.time_ns()}.json';p.write_text(json.dumps(report,indent=2));print(json.dumps(report,indent=2),p)
    proc.terminate();proc.wait(timeout=10);ex.shutdown();n.destroy_node();source.destroy_node();rclpy.try_shutdown()
if report['status']!='passed':raise SystemExit(1)

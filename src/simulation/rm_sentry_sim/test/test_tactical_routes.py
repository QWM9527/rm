import sys
from pathlib import Path
import rclpy
from rclpy.duration import Duration
from action_msgs.msg import GoalStatus
from nav_msgs.msg import OccupancyGrid
from sentry_interfaces.msg import TacticalIntent
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'scripts'))
from tactical_navigation import TacticalNavigation


def set_costmap(node,values=None,frame=None,age=0.):
    msg=OccupancyGrid()
    msg.header.stamp=(node.get_clock().now()-Duration(seconds=age)).to_msg()
    msg.header.frame_id=node.frame if frame is None else frame
    msg.info.resolution=1.;msg.info.width=10;msg.info.height=10
    msg.info.origin.position.x=0.;msg.info.origin.position.y=0.
    msg.data=[0]*100 if values is None else values
    node._on_costmap(msg)


def test_known_strategy_route_runs_unknown_route_reports_error():
    rclpy.init()
    n=TacticalNavigation()
    try:
        n.routes={'STRATEGY_GOAL':[-3.3,-2.,0.]}
        m=TacticalIntent();m.header.stamp=n.get_clock().now().to_msg()
        m.source_version=1;m.sequence=1;m.valid_for_s=.3;m.task='STRATEGY_GOAL'
        m.route_key='STRATEGY_GOAL';m.navigation_requested=True
        n.intent(m)
        assert n.active and n.points==[-3.3,-2.,0.] and n.error is None
        m.sequence=2;m.route_key='MISSING';m.header.stamp=n.get_clock().now().to_msg()
        n.intent(m)
        assert not n.active and n.error=='unknown_route: MISSING'
    finally:
        n.destroy_node();rclpy.try_shutdown()


def test_patrol_loop_restarts_after_last_waypoint():
    rclpy.init()
    n=TacticalNavigation()
    try:
        class Done:
            def result(self):
                class Result:
                    status=GoalStatus.STATUS_SUCCEEDED
                return Result()
        n.points=[0.,0.,0.,1.,0.,0.]
        n.loop=True;n.patrol_restart_delay_s=0.;n.active=True;n.epoch=0;n.index=0
        n.done(Done(),0)
        assert n.index==1 and n.active
        n.done(Done(),0)
        assert n.index==0 and n.active
    finally:
        n.destroy_node();rclpy.try_shutdown()


def test_pursue_requires_arena_and_tracks_target():
    rclpy.init()
    n=TacticalNavigation()
    try:
        n.pursue_stop_distance_m=0.
        m=TacticalIntent();m.source_version=1;m.sequence=1;m.valid_for_s=.3
        m.task='PURSUE';m.route_key='PURSUE';m.navigation_requested=True
        m.header.frame_id=n.frame
        m.target_id=7;m.target_x_m=1.;m.target_y_m=2.
        m.header.stamp=n.get_clock().now().to_msg()
        n.intent(m)
        assert n.task=='PURSUE' and not n.active and n.error=='pursue_arena_unconfigured'

        n.pursue_arena=[(-5.,-5.),(5.,-5.),(5.,5.),(-5.,5.)]
        set_costmap(n)
        m.sequence=2;m.header.stamp=n.get_clock().now().to_msg();n.intent(m)
        assert n.active and n.error is None and n.points==[1.,2.,0.]

        m.sequence=3;m.target_x_m=50.;m.header.stamp=n.get_clock().now().to_msg();n.intent(m)
        assert not n.active and n.error=='pursue_target_outside_arena'

        m.sequence=4;m.target_x_m=2.;m.header.stamp=n.get_clock().now().to_msg();n.intent(m)
        assert n.active and n.error is None and n.points==[2.,2.,0.]
    finally:
        n.destroy_node();rclpy.try_shutdown()


def test_pursue_rejects_invalid_costmap():
    rclpy.init()
    n=TacticalNavigation()
    try:
        n.pursue_stop_distance_m=0.
        n.pursue_arena=[(-5.,-5.),(5.,-5.),(5.,5.),(-5.,5.)]
        m=TacticalIntent();m.source_version=1;m.sequence=1;m.valid_for_s=.3
        m.task='PURSUE';m.route_key='PURSUE';m.navigation_requested=True
        m.header.frame_id=n.frame;m.target_id=7;m.target_x_m=1.;m.target_y_m=2.
        m.header.stamp=n.get_clock().now().to_msg()
        n.intent(m)
        assert n.error=='pursue_costmap_unavailable'

        values=[0]*100;values[2*10+1]=-1
        set_costmap(n,values)
        m.sequence=2;m.header.stamp=n.get_clock().now().to_msg();n.intent(m)
        assert n.error=='pursue_target_unknown'

        values=[0]*100;values[2*10+1]=100
        set_costmap(n,values)
        m.sequence=3;m.header.stamp=n.get_clock().now().to_msg();n.intent(m)
        assert n.error=='pursue_target_occupied'

        set_costmap(n,age=5.)
        m.sequence=4;m.header.stamp=n.get_clock().now().to_msg();n.intent(m)
        assert n.error=='pursue_costmap_stale'

        set_costmap(n,frame='other_frame')
        m.sequence=5;m.header.stamp=n.get_clock().now().to_msg();n.intent(m)
        assert n.error=='costmap_frame_mismatch'
    finally:
        n.destroy_node();rclpy.try_shutdown()


def test_pursue_uses_standoff_goal_and_reports_arrival():
    rclpy.init()
    n=TacticalNavigation()
    try:
        n.pursue_arena=[(-5.,-5.),(5.,-5.),(5.,5.),(-5.,5.)]
        n.pursue_stop_distance_m=.5
        n._pursue_robot_pose=lambda:(0.,0.)
        set_costmap(n)
        m=TacticalIntent();m.source_version=1;m.sequence=1;m.valid_for_s=.3
        m.task='PURSUE';m.route_key='PURSUE';m.navigation_requested=True
        m.header.frame_id=n.frame;m.target_id=7;m.target_x_m=2.;m.target_y_m=2.
        m.header.stamp=n.get_clock().now().to_msg()
        n.intent(m)
        assert n.active and n.error is None
        assert abs(n.points[0]-2.+0.5/2**0.5)<1e-6
        assert abs(n.points[1]-2.+0.5/2**0.5)<1e-6
        m.sequence=2;m.target_x_m=.2;m.target_y_m=.2
        m.header.stamp=n.get_clock().now().to_msg()
        n.intent(m)
        assert not n.active and n.error=='pursue_stop_distance_reached'
    finally:
        n.destroy_node();rclpy.try_shutdown()


import pytest
from rclpy.duration import Duration
from unified_tunnel_navigation import UnifiedTunnelNavigation


@pytest.fixture(params=[TacticalNavigation, UnifiedTunnelNavigation])
def executor(request):
    rclpy.init()
    node=request.param()
    node.routes={'PATROL':[0.,0.,0.], 'DEFEND':[1.,1.,0.]}
    try:
        yield node
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


def send_route(node,seq,key,age=0.,frame=''):
    msg=TacticalIntent(sequence=seq,source_version=1,task=key,route_key=key,
                       valid_for_s=.5,navigation_requested=True)
    msg.header.stamp=(node.get_clock().now()-Duration(seconds=age)).to_msg()
    msg.header.frame_id=frame
    node.intent(msg)


def test_remaining_lifetime_and_recovery(executor,monkeypatch):
    n=executor
    import tactical_navigation
    from types import SimpleNamespace
    clock=[100.]
    monkeypatch.setattr(tactical_navigation,'time',SimpleNamespace(monotonic=lambda:clock[0]))
    send_route(n,1,'PATROL',.35)
    assert n.active
    clock[0]+=.2
    n.watch()
    assert not n.active and n.task is None and n.error=='intent expired'
    send_route(n,2,'PATROL')
    assert n.active
    send_route(n,3,'PATROL',1.)
    assert not n.active
    send_route(n,4,'PATROL')
    assert n.active and n.error is None


def test_pending_preemption_and_stop(executor):
    n=executor
    send_route(n,1,'PATROL')
    n.pending=True
    old=n.epoch
    send_route(n,2,'DEFEND')
    assert not n.active
    from types import SimpleNamespace
    n.accept(SimpleNamespace(result=lambda:SimpleNamespace(accepted=False)),old)
    n._rearm_tick()
    assert n.active and n.points==n.routes['DEFEND']
    n.pending=True
    send_route(n,3,'PATROL')
    n.stop()
    n.pending=False
    n._rearm_tick()
    assert not n.active


def test_route_errors_and_frame_guard(executor):
    n=executor
    send_route(n,1,'MISSING')
    assert n.error=='unknown_route: MISSING' and not n.active
    n.pursue_arena=[(-2.,-2.),(2.,-2.),(2.,2.),(-2.,2.)]
    send_route(n,2,'PURSUE',frame='map')
    assert n.error=='target_frame_mismatch' and not n.active
    send_route(n,3,'PATROL')
    assert n.active and n.error is None


def test_estop_blocks_motion_until_release_and_normal(executor,monkeypatch):
    from std_msgs.msg import Bool
    from sentry_interfaces.msg import SafetyStatus
    n=executor
    commands=[]
    if isinstance(n,UnifiedTunnelNavigation):
        n.tunnel_active=True
        n.tunnel_phase='PASSAGE'
        n.tunnel_request_latched=True
        monkeypatch.setattr(n.cmd_pub,'publish',commands.append)
    n.estop(Bool(data=True))
    if isinstance(n,UnifiedTunnelNavigation):
        assert not n.tunnel_active and n.tunnel_blocked and not n.tunnel_request_latched
        assert commands and commands[-1]==type(commands[-1])()
    normal=SafetyStatus(source_version=1,state='NORMAL',motion_permitted=True)
    n.safety(normal)
    send_route(n,1,'PATROL')
    n.control(Bool(data=True))
    assert not n.active
    n.estop(Bool(data=False))
    send_route(n,2,'PATROL')
    assert not n.active
    n.safety(normal)
    assert not n.active
    n.control(Bool(data=True))
    assert not n.active
    send_route(n,3,'PATROL')
    assert n.active


def test_malformed_map_fails_closed(executor):
    n=executor
    for length in (0,99,101):
        set_costmap(n,[0]*length)
        assert n._costmap_ok(0.,0.)==(False,'pursue_costmap_invalid')
    for value in (float('nan'),float('inf'),0.,-1.):
        set_costmap(n)
        n._costmap.info.resolution=value
        assert n._costmap_ok(0.,0.)==(False,'pursue_costmap_invalid')
    set_costmap(n)
    n._costmap.info.origin.position.x=float('nan')
    assert n._costmap_ok(0.,0.)==(False,'pursue_costmap_invalid')

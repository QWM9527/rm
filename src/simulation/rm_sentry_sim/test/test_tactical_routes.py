import sys
from pathlib import Path
import rclpy
from action_msgs.msg import GoalStatus
from sentry_interfaces.msg import TacticalIntent
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'scripts'))
from tactical_navigation import TacticalNavigation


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
        m=TacticalIntent();m.source_version=1;m.sequence=1;m.valid_for_s=.3
        m.task='PURSUE';m.route_key='PURSUE';m.navigation_requested=True
        m.target_id=7;m.target_x_m=1.;m.target_y_m=2.
        m.header.stamp=n.get_clock().now().to_msg()
        n.intent(m)
        assert n.task=='PURSUE' and not n.active and n.error=='pursue_arena_unconfigured'

        n.pursue_arena=[(-5.,-5.),(5.,-5.),(5.,5.),(-5.,5.)]
        m.sequence=2;m.header.stamp=n.get_clock().now().to_msg();n.intent(m)
        assert n.active and n.error is None and n.points==[1.,2.,0.]

        m.sequence=3;m.target_x_m=50.;m.header.stamp=n.get_clock().now().to_msg();n.intent(m)
        assert not n.active and n.error=='pursue_target_outside_arena'

        m.sequence=4;m.target_x_m=2.;m.header.stamp=n.get_clock().now().to_msg();n.intent(m)
        assert n.active and n.error is None and n.points==[2.,2.,0.]
    finally:
        n.destroy_node();rclpy.try_shutdown()

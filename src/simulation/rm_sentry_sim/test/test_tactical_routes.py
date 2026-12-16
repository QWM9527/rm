import sys
from pathlib import Path
import rclpy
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

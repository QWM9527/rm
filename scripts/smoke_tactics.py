"""ROS blackboard/preemption/freshness test; produces no actuator commands."""
import subprocess,time
import rclpy
from rclpy.node import Node
from ament_index_python.packages import get_package_prefix
from pathlib import Path
from sentry_interfaces.msg import TacticalState,TacticalIntent,SafetyStatus,LocalizationStatus,StrategyState

def main():
    rclpy.init();node=Node('tactical_scenario_source');result=[]
    pubs=[node.create_publisher(cls,topic,10) for cls,topic in [(TacticalState,'tactical/state'),(SafetyStatus,'safety/status'),(LocalizationStatus,'localization/status'),(StrategyState,'strategy/state')]]
    node.create_subscription(TacticalIntent,'tactical/intent',lambda m:result.append(m),10)
    process=subprocess.Popen([str(Path(get_package_prefix('sentry_decision'))/'lib/sentry_decision/tactical_tree')])
    state=TacticalState();state.source_version=1;state.valid=True;state.match_active=True;state.alive=True;state.hp_ratio=1.;state.ammo_remaining=100;state.aim_ready=True;state.fire_solution_valid=True
    safety=SafetyStatus();safety.source_version=1;safety.state='NORMAL';safety.motion_permitted=True;safety.fire_permitted=True
    loc=LocalizationStatus();loc.source_version=1;loc.tracking_ok=True
    strategy=StrategyState();strategy.source_version=1;strategy.valid=True
    def spin(seconds,publish=True):
        end=time.monotonic()+seconds
        while time.monotonic()<end:
            if publish:
                for pub,msg in zip(pubs,[state,safety,loc,strategy]):msg.header.stamp=node.get_clock().now().to_msg();pub.publish(msg)
            rclpy.spin_once(node,timeout_sec=.02)
    def expect(task):
        spin(.3);assert result and result[-1].task==task,(task,result[-1].task if result else 'no output')
    try:
        spin(2.);expect('PATROL');state.hp_ratio=.2;state.supply_available=True;expect('RESUPPLY')
        state.hp_ratio=.5;expect('RESUPPLY');state.hp_ratio=.9;state.at_supply=True;expect('PATROL')
        state.base_threat=True;expect('DEFEND');state.base_threat=False;state.target_tracking=True;state.target_age_s=.1;state.target_confidence=.9;state.target_range_m=2.;spin(2.2);expect('ENGAGE');assert result[-1].fire_permitted
        state.ally_in_line_of_fire=True;expect('ENGAGE');assert not result[-1].fire_permitted
        state.ally_in_line_of_fire=False;state.heat_blocked=True;expect('ENGAGE');assert not result[-1].fire_permitted
        state.hp_ratio=float('nan');expect('SAFE_STOP');state.hp_ratio=.9
        state.source_version=99;expect('SAFE_STOP');state.source_version=1
        loc.tracking_ok=False;expect('RELOCALIZE');loc.tracking_ok=True
        spin(.8,publish=False);assert result[-1].task=='SAFE_STOP' and not result[-1].navigation_requested and not result[-1].fire_permitted
        state.target_tracking=False;state.operator_goal_valid=True;state.operator_goal_age_s=.1
        expect('PATROL');assert result[-1].task!='OPERATOR_GOAL'
        strategy.strategy_goal_valid=True;strategy.strategy_goal_age_s=.1;strategy.strategy_goal_route_key='STRATEGY_GOAL'
        expect('STRATEGY_GOAL');assert result[-1].route_key=='STRATEGY_GOAL'
        state.pursue_valid=True;state.pursue_target_id=7;state.pursue_target_x_m=1.;state.pursue_target_y_m=2.
        expect('PURSUE');assert result[-1].route_key=='PURSUE' and result[-1].target_id==7
        assert abs(result[-1].target_x_m-1.)<1e-6 and abs(result[-1].target_y_m-2.)<1e-6
        state.pursue_valid=False;expect('STRATEGY_GOAL')
        print('PASS: ROS tactical selection, recovery hysteresis, preemption, fire interlock, stale-input stop, match-mode gate, strategy-goal route, pursue task/target')
    finally:
        process.terminate()
        try:process.wait(timeout=5)
        except subprocess.TimeoutExpired:process.kill();process.wait()
        node.destroy_node();rclpy.shutdown()
if __name__=='__main__':main()

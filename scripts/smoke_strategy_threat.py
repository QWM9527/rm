"""ROS smoke test for strategy base-threat and tunnel decisions."""
import subprocess
import tempfile
import time
from pathlib import Path

import rclpy
from ament_index_python.packages import get_package_prefix
from geometry_msgs.msg import TransformStamped
from rclpy.node import Node
from tf2_ros import StaticTransformBroadcaster

from sentry_interfaces.msg import (
    MatchState,
    PerceptionContact,
    PerceptionContacts,
    SafetyStatus,
    StrategyState,
)


def main():
    rclpy.init()
    node = Node("strategy_threat_scenario_source")
    match = MatchState()
    match.source_version = 1
    match.valid = True
    match.match_active = True
    match.phase = "EARLY"
    match.alive = True
    match.hp_ratio = 1.0
    match.ammo_remaining = 100
    match.own_control_degree = 10.0
    match.enemy_control_degree = 8.0
    contacts = PerceptionContacts()
    contacts.source_version = 1
    contacts.valid = True
    contacts.coverage_complete = True
    enemy = PerceptionContact()
    enemy.id = 7
    enemy.classification = PerceptionContact.CLASS_ENEMY
    enemy.confidence = 0.9
    enemy.age_s = 0.1
    enemy.range_m = 3.0
    enemy.bearing_rad = 0.0
    enemy.relative_x_m = 2.2
    enemy.relative_y_m = 4.2
    enemy.position_valid = True
    contacts.contacts = [enemy]
    safety = SafetyStatus()
    safety.source_version = 1
    safety.state = "NORMAL"
    latest = []
    for cls, topic in (
        (MatchState, "match/state"),
        (PerceptionContacts, "perception/contacts"),
        (SafetyStatus, "safety/status"),
    ):
        setattr(node, "pub_" + topic.split("/")[0], node.create_publisher(cls, topic, 10))
    node.create_subscription(StrategyState, "strategy/state", lambda m: latest.append(m), 10)
    transform = TransformStamped()
    transform.header.frame_id = "map"
    transform.child_frame_id = "base_link"
    transform.transform.rotation.w = 1.0
    broadcaster = StaticTransformBroadcaster(node)
    broadcaster.sendTransform(transform)
    params = tempfile.NamedTemporaryFile("w", suffix=".yaml", delete=False)
    params.write(
        "strategy_adapter:\n"
        "  ros__parameters:\n"
        "    defended_points_json: \"[[2.0, 4.0]]\"\n"
        "    base_threat_radius_m: 0.5\n"
        "    tunnel_required_routes_json: '[\"STRATEGY_GOAL\"]'\n"
        "    tunnel_confirmed_routes_json: '[\"STRATEGY_GOAL\"]'\n"
        "    pursue_enabled: true\n"
        "    chase_leash_m: 4.0\n"
        "    chase_max_target_range_m: 4.0\n"
        "    chase_max_duration_s: 3.0\n"
        "    target_lost_timeout_s: 0.5\n"
    )
    params.close()
    process = subprocess.Popen(
        [
            str(
                Path(get_package_prefix("sentry_strategy"))
                / "lib"
                / "sentry_strategy"
                / "strategy_adapter"
            ),
            "--ros-args",
            "--params-file",
            params.name,
        ]
    )

    def publish():
        now = node.get_clock().now().to_msg()
        for message in (match, contacts, safety):
            message.header.stamp = now
        node.pub_match.publish(match)
        node.pub_perception.publish(contacts)
        node.pub_safety.publish(safety)

    def spin(seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            publish()
            rclpy.spin_once(node, timeout_sec=0.02)

    def expect(predicate, timeout=5.0):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            spin(0.1)
            if latest and predicate(latest[-1]):
                return latest[-1]
        raise AssertionError("strategy state did not reach expected condition")

    try:
        spin(0.5)
        state = expect(
            lambda m: m.valid
            and m.base_threat
            and m.tunnel_required
            and m.tunnel_route_confirmed
            and m.strategy_goal_route_key == "STRATEGY_GOAL"
        )
        assert state.strategy_goal_valid

        contacts.contacts[0].relative_x_m = 7.0
        contacts.contacts[0].relative_y_m = 8.0
        expect(lambda m: not m.base_threat)

        safety.state = "APPROACH_TUNNEL"
        spin(0.4)
        safety.state = "PASS_TUNNEL"
        spin(0.4)
        safety.state = "NORMAL"
        state = expect(lambda m: not m.tunnel_required)
        assert state.strategy_goal_route_key == "STRATEGY_GOAL"
        contacts.contacts[0].relative_x_m = 2.0
        contacts.contacts[0].relative_y_m = 0.0
        state = expect(
            lambda m: m.pursue_valid
            and m.pursue_target_id == 7
            and abs(m.pursue_target_x_m - 2.0) < 1e-6
            and abs(m.pursue_target_y_m) < 1e-6
        )
        contacts.contacts[0].relative_x_m = 0.4
        contacts.contacts[0].relative_y_m = 0.0
        expect(lambda m: not m.pursue_valid)
        contacts.contacts[0].relative_x_m = 10.0
        contacts.contacts[0].relative_y_m = 10.0
        expect(lambda m: not m.pursue_valid)
        print(
            "PASS: strategy base-threat TF/radius, tunnel route request/confirmation, "
            "completion latch, bounded pursue target selection and stop distance"
        )
    finally:
        process.terminate()
        try:
            process.wait(timeout=5)
        except subprocess.TimeoutExpired:
            process.kill()
            process.wait()
        Path(params.name).unlink(missing_ok=True)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()

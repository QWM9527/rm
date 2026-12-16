"""ROS smoke test for the tactical input handoff; no actuators."""
import subprocess
import time
from pathlib import Path

import rclpy
from ament_index_python.packages import get_package_prefix
from rclpy.node import Node

from sentry_interfaces.msg import (
    AimStatus,
    MatchState,
    PerceptionContact,
    PerceptionContacts,
    StrategyState,
    TacticalState,
)


def main():
    rclpy.init()
    node = Node("input_scenario_source")
    match = MatchState()
    match.source_version = 1
    match.valid = True
    match.match_active = True
    match.paused = False
    match.phase = "EARLY"
    match.time_remaining_s = 240.0
    match.own_control_degree = 10.0
    match.enemy_control_degree = 8.0
    match.alive = True
    match.hp_ratio = 1.0
    match.ammo_remaining = 100
    contacts = PerceptionContacts()
    contacts.source_version = 1
    contacts.valid = True
    contacts.coverage_complete = True
    contacts.contacts = [
        PerceptionContact(
            id=7,
            classification=PerceptionContact.CLASS_ENEMY,
            confidence=0.9,
            age_s=0.1,
            range_m=3.0,
            bearing_rad=0.0,
            position_valid=True,
        ),
        PerceptionContact(
            id=8,
            classification=PerceptionContact.CLASS_FRIEND,
            confidence=0.9,
            age_s=0.1,
            range_m=2.0,
            bearing_rad=0.5,
            position_valid=True,
        ),
    ]
    aim = AimStatus()
    aim.source_version = 1
    aim.valid = True
    aim.target_id = 7
    aim.tracking = True
    aim.aim_ready = True
    aim.fire_solution_valid = True
    aim.target_age_s = 0.1
    aim.target_confidence = 0.9
    aim.target_range_m = 3.0
    aim.heat_blocked = False
    strategy = StrategyState()
    strategy.source_version = 1
    strategy.valid = True
    latest = []
    for cls, topic in (
        (MatchState, "match/state"),
        (PerceptionContacts, "perception/contacts"),
        (AimStatus, "vision/aim_status"),
        (StrategyState, "strategy/state"),
    ):
        setattr(node, "pub_" + topic.split("/")[0], node.create_publisher(cls, topic, 10))
    node.create_subscription(TacticalState, "tactical/state", lambda m: latest.append(m), 10)
    process = subprocess.Popen(
        [
            str(
                Path(get_package_prefix("sentry_input"))
                / "lib"
                / "sentry_input"
                / "tactical_input_adapter"
            )
        ]
    )

    def publish():
        now = node.get_clock().now().to_msg()
        for message in (match, contacts, aim, strategy):
            message.header.stamp = now
        node.pub_match.publish(match)
        node.pub_perception.publish(contacts)
        node.pub_vision.publish(aim)
        node.pub_strategy.publish(strategy)

    def spin(seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            publish()
            rclpy.spin_once(node, timeout_sec=0.02)

    def expect(predicate, timeout=4.0):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            spin(0.1)
            if latest and predicate(latest[-1]):
                return latest[-1]
        raise AssertionError("tactical state did not reach expected condition")

    try:
        spin(0.5)
        state = expect(
            lambda m: m.valid and m.target_tracking and not m.ally_in_line_of_fire
        )
        assert state.aim_ready and state.fire_solution_valid
        assert abs(state.target_confidence - 0.9) < 1e-6
        assert state.base_threat is False and state.tunnel_required is False

        contacts.contacts[1].bearing_rad = 0.05
        contacts.contacts[1].range_m = 1.5
        expect(lambda m: m.target_tracking and m.ally_in_line_of_fire)

        contacts.contacts[1].bearing_rad = 0.5
        contacts.contacts[1].range_m = 2.0
        expect(lambda m: not m.ally_in_line_of_fire)

        contacts.contacts[1].classification = PerceptionContact.CLASS_UNKNOWN
        contacts.contacts[1].bearing_rad = 0.05
        contacts.contacts[1].range_m = 1.5
        expect(lambda m: m.ally_in_line_of_fire)

        contacts.coverage_complete = False
        contacts.contacts[1].bearing_rad = 0.5
        expect(lambda m: m.ally_in_line_of_fire)

        contacts.contacts = [
            PerceptionContact(
                id=7,
                classification=PerceptionContact.CLASS_FRIEND,
                confidence=0.9,
                age_s=0.1,
                range_m=3.0,
                bearing_rad=0.0,
                position_valid=True,
            )
        ]
        expect(lambda m: not m.target_tracking and not m.aim_ready)

        contacts.contacts[0].classification = PerceptionContact.CLASS_ENEMY
        contacts.coverage_complete = True
        aim.valid = False
        expect(lambda m: not m.target_tracking and m.heat_blocked)
        strategy.base_threat = True
        strategy.tunnel_required = True
        strategy.tunnel_route_confirmed = True
        strategy.pursue_valid = True
        strategy.pursue_target_id = 7
        strategy.pursue_target_x_m = 1.25
        strategy.pursue_target_y_m = 2.5
        expect(
            lambda m: m.base_threat
            and m.tunnel_required
            and m.tunnel_route_confirmed
            and m.pursue_valid
            and m.pursue_target_id == 7
            and abs(m.pursue_target_x_m - 1.25) < 1e-6
            and abs(m.pursue_target_y_m - 2.5) < 1e-6
        )
        print(
            "PASS: tactical input target handoff, friend/unknown line-of-fire, "
            "coverage gating, target-class rejection, invalid aim fail-closed, "
            "strategy base-threat/tunnel/pursue field copy"
        )
    finally:
        process.terminate()
        try:
            process.wait(timeout=5)
        except subprocess.TimeoutExpired:
            process.kill()
            process.wait()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()

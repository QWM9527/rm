"""ROS smoke test for the autonomous strategy adapter; no actuators."""
import subprocess
import time
from pathlib import Path

import rclpy
from ament_index_python.packages import get_package_prefix
from rclpy.node import Node

from sentry_interfaces.msg import (
    MatchState,
    PerceptionContact,
    PerceptionContacts,
    StrategyState,
)


def main():
    rclpy.init()
    node = Node("strategy_scenario_source")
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
    latest = []
    match_pub = node.create_publisher(MatchState, "match/state", 10)
    contacts_pub = node.create_publisher(PerceptionContacts, "perception/contacts", 10)
    node.create_subscription(StrategyState, "strategy/state", lambda m: latest.append(m), 10)
    process = subprocess.Popen(
        [
            str(
                Path(get_package_prefix("sentry_strategy"))
                / "lib"
                / "sentry_strategy"
                / "strategy_adapter"
            )
        ]
    )

    def publish(publish_inputs=True):
        now = node.get_clock().now().to_msg()
        if publish_inputs:
            match.header.stamp = now
            contacts.header.stamp = now
            match_pub.publish(match)
            contacts_pub.publish(contacts)

    def spin(seconds, publish_inputs=True):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            publish(publish_inputs)
            rclpy.spin_once(node, timeout_sec=0.02)

    def expect(posture, goal, timeout=4.0):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            spin(0.1)
            if latest and latest[-1].posture == posture:
                assert latest[-1].strategy_goal_valid == goal, (
                    latest[-1].posture,
                    latest[-1].strategy_goal_valid,
                )
                return latest[-1]
        raise AssertionError(f"no {posture} strategy output")

    try:
        spin(0.5)
        state = expect("AGGRESSIVE", True)
        assert state.strategy_goal_route_key == "STRATEGY_GOAL"
        assert state.phase == "EARLY"

        contacts.contacts = [
            PerceptionContact(classification=PerceptionContact.CLASS_ENEMY, confidence=0.9, age_s=0.1)
            for _ in range(3)
        ] + [
            PerceptionContact(classification=PerceptionContact.CLASS_FRIEND, confidence=0.9, age_s=0.1)
        ]
        state = expect("DEFENSIVE", False)
        assert state.local_enemy_count == 3
        assert not state.local_superiority_ok

        contacts.contacts = []
        match.phase = "LATE"
        match.own_control_degree = 20.0
        match.enemy_control_degree = 10.0
        expect("DEFENSIVE", False)

        match.enemy_control_degree = 20.5
        expect("AGGRESSIVE", True)

        spin(0.7, publish_inputs=False)
        assert not latest[-1].valid and not latest[-1].strategy_goal_valid
        print(
            "PASS: strategy adapter phase/control-degree posture, camera local-count "
            "downgrade, goal route, stale-input invalidation"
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

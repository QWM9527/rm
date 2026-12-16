"""ROS 2 adapter for the autonomous strategy policy."""

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.time import Time

from sentry_interfaces.msg import (
    MatchState,
    PerceptionContact,
    PerceptionContacts,
    StrategyState,
)

from .logic import (
    FRIEND,
    ENEMY,
    UNKNOWN,
    ContactSnapshot,
    MatchSnapshot,
    PerceptionSnapshot,
    StrategyConfig,
    evaluate,
)


class StrategyAdapter(Node):
    def __init__(self):
        super().__init__("strategy_adapter")
        self._timeout_s = float(self.declare_parameter("input_timeout_s", 0.5).value)
        confidence = float(
            self.declare_parameter("perception_confidence_min", 0.7).value
        )
        age_max = float(
            self.declare_parameter("perception_age_max_s", 0.5).value
        )
        margin = int(self.declare_parameter("local_superiority_margin", 0).value)
        lead_threshold = float(
            self.declare_parameter("control_degree_lead_threshold", 0.0).value
        )
        if self._timeout_s <= 0 or age_max <= 0 or margin < 0 or lead_threshold < 0:
            raise ValueError("invalid strategy input/limit parameters")
        if not 0.0 <= confidence <= 1.0:
            raise ValueError("perception_confidence_min must be in [0, 1]")

        self._cfg = StrategyConfig(
            aggressive_enabled=bool(
                self.declare_parameter("aggressive_enabled", True).value
            ),
            aggressive_route_key=str(
                self.declare_parameter("aggressive_route_key", "STRATEGY_GOAL").value
            ),
            balanced_route_key=str(
                self.declare_parameter("balanced_route_key", "").value
            ),
            defensive_route_key=str(
                self.declare_parameter("defensive_route_key", "").value
            ),
            control_degree_lead_threshold=lead_threshold,
            perception_confidence_min=confidence,
            perception_age_max_s=age_max,
            local_superiority_margin=margin,
        )

        self._match = None
        self._match_at = None
        self._contacts = None
        self._contacts_at = None
        self.create_subscription(MatchState, "match/state", self._on_match, 10)
        self.create_subscription(
            PerceptionContacts, "perception/contacts", self._on_contacts, 10
        )
        self._pub = self.create_publisher(StrategyState, "strategy/state", 10)
        self.create_timer(0.1, self._tick)
        self.get_logger().info(
            "strategy adapter ready; aggressive=%s route=%r"
            % (self._cfg.aggressive_enabled, self._cfg.aggressive_route_key)
        )

    def _on_match(self, msg):
        self._match = msg
        self._match_at = self.get_clock().now()

    def _on_contacts(self, msg):
        self._contacts = msg
        self._contacts_at = self.get_clock().now()

    def _fresh(self, stamp):
        age = (self.get_clock().now() - Time.from_msg(stamp)).nanoseconds * 1e-9
        return -0.1 <= age < self._timeout_s

    def _match_snapshot(self):
        msg = self._match
        if (
            msg is None
            or self._match_at is None
            or not self._fresh(msg.header.stamp)
            or msg.source_version != 1
            or not msg.valid
        ):
            return MatchSnapshot()
        return MatchSnapshot(
            valid=True,
            match_active=bool(msg.match_active),
            paused=bool(msg.paused),
            phase=str(msg.phase),
            time_remaining_s=float(msg.time_remaining_s),
            own_control_degree=float(msg.own_control_degree),
            enemy_control_degree=float(msg.enemy_control_degree),
            alive=bool(msg.alive),
            hp_ratio=float(msg.hp_ratio),
            ammo_remaining=int(msg.ammo_remaining),
            at_supply=bool(msg.at_supply),
            supply_available=bool(msg.supply_available),
        )

    def _perception_snapshot(self):
        msg = self._contacts
        if (
            msg is None
            or self._contacts_at is None
            or not self._fresh(msg.header.stamp)
            or msg.source_version != 1
            or not msg.valid
        ):
            return PerceptionSnapshot()
        transit_age = max(0.0, (self.get_clock().now() - Time.from_msg(msg.header.stamp)).nanoseconds * 1e-9)
        contents = []
        for item in msg.contacts:
            if item.classification == PerceptionContact.CLASS_FRIEND:
                classification = FRIEND
            elif item.classification == PerceptionContact.CLASS_ENEMY:
                classification = ENEMY
            else:
                classification = UNKNOWN
            contents.append(
                ContactSnapshot(
                    classification=classification,
                    confidence=float(item.confidence),
                    age_s=(float(item.age_s) + transit_age if float(item.age_s) >= 0 else float(item.age_s)),
                )
            )
        return PerceptionSnapshot(
            valid=True,
            coverage_complete=bool(msg.coverage_complete),
            contacts=tuple(contents),
        )

    def _tick(self):
        match = self._match_snapshot()
        perception = self._perception_snapshot()
        decision = evaluate(match, perception, self._cfg)
        out = StrategyState()
        out.header.stamp = self.get_clock().now().to_msg()
        out.header.frame_id = "map"
        out.source_version = 1
        out.valid = decision.valid
        out.phase = decision.phase
        out.time_remaining_s = match.time_remaining_s if match.valid else 0.0
        out.own_control_degree = match.own_control_degree if match.valid else 0.0
        out.enemy_control_degree = match.enemy_control_degree if match.valid else 0.0
        out.posture = decision.posture
        out.strategy_goal_valid = decision.strategy_goal_valid
        goal_age = 0.0
        if match.valid and self._match is not None:
            goal_age = (self.get_clock().now() - Time.from_msg(self._match.header.stamp)).nanoseconds * 1e-9
        out.strategy_goal_age_s = max(0.0, min(goal_age, self._timeout_s))
        out.strategy_goal_route_key = decision.strategy_goal_route_key
        out.local_enemy_count = decision.local_enemy_count
        out.local_friend_count = decision.local_friend_count
        out.local_superiority_ok = decision.local_superiority_ok
        out.reason = decision.reason
        self._pub.publish(out)


def main():
    rclpy.init()
    node = StrategyAdapter()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()

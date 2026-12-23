"""ROS 2 adapter producing the V0.1 TacticalState from P0 interfaces."""

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.time import Time

from sentry_interfaces.msg import (
    AimStatus,
    MatchState,
    PerceptionContact,
    PerceptionContacts,
    StrategyState,
    TacticalState,
)

from .logic import (
    ENEMY,
    FRIEND,
    UNKNOWN,
    AimSnapshot,
    ContactSnapshot,
    InputConfig,
    MatchSnapshot,
    PerceptionSnapshot,
    evaluate,
)


class TacticalInputAdapter(Node):
    def __init__(self):
        super().__init__("tactical_input_adapter")
        timeout = float(self.declare_parameter("input_timeout_s", 0.5).value)
        confidence = float(
            self.declare_parameter("perception_confidence_min", 0.7).value
        )
        age_max = float(
            self.declare_parameter("perception_age_max_s", 0.5).value
        )
        target_confidence = float(
            self.declare_parameter("target_confidence_min", 0.7).value
        )
        cone = float(self.declare_parameter("ally_fire_cone_rad", 0.15).value)
        margin = float(
            self.declare_parameter("ally_fire_range_margin_m", 0.5).value
        )
        if (
            timeout <= 0
            or age_max <= 0
            or cone <= 0
            or cone > 3.141592653589793
            or margin < 0
        ):
            raise ValueError("invalid input timeout/cone/margin parameters")
        if not (
            0.0 <= confidence <= 1.0 and 0.0 <= target_confidence <= 1.0
        ):
            raise ValueError("confidence thresholds must be in [0, 1]")
        self._timeout = timeout
        self._cfg = InputConfig(
            perception_confidence_min=confidence,
            perception_age_max_s=age_max,
            target_confidence_min=target_confidence,
            ally_fire_cone_rad=cone,
            ally_fire_range_margin_m=margin,
        )
        self._match = None
        self._match_at = None
        self._contacts = None
        self._contacts_at = None
        self._aim = None
        self._aim_at = None
        self._strategy = None
        self._strategy_at = None
        self.create_subscription(MatchState, "match/state", self._on_match, 10)
        self.create_subscription(
            PerceptionContacts, "perception/contacts", self._on_contacts, 10
        )
        self.create_subscription(AimStatus, "vision/aim_status", self._on_aim, 10)
        self.create_subscription(
            StrategyState, "strategy/state", self._on_strategy, 10
        )
        self._pub = self.create_publisher(TacticalState, "tactical/state", 10)
        self.create_timer(0.1, self._tick)
        self.get_logger().info("tactical input adapter ready")

    def _on_match(self, msg):
        self._match = msg
        self._match_at = self.get_clock().now()

    def _on_contacts(self, msg):
        self._contacts = msg
        self._contacts_at = self.get_clock().now()

    def _on_aim(self, msg):
        self._aim = msg
        self._aim_at = self.get_clock().now()

    def _on_strategy(self, msg):
        self._strategy = msg
        self._strategy_at = self.get_clock().now()

    def _fresh(self, stamp):
        age = (self.get_clock().now() - Time.from_msg(stamp)).nanoseconds * 1e-9
        return -0.1 <= age < self._timeout

    def _transit_age(self, stamp):
        return max(
            0.0,
            (self.get_clock().now() - Time.from_msg(stamp)).nanoseconds * 1e-9,
        )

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
        transit = self._transit_age(msg.header.stamp)
        contents = []
        for item in msg.contacts:
            if item.classification == PerceptionContact.CLASS_FRIEND:
                classification = FRIEND
            elif item.classification == PerceptionContact.CLASS_ENEMY:
                classification = ENEMY
            else:
                classification = UNKNOWN
            age = (
                float(item.age_s) + transit
                if float(item.age_s) >= 0.0
                else float(item.age_s)
            )
            contents.append(
                ContactSnapshot(
                    id=int(item.id),
                    classification=classification,
                    confidence=float(item.confidence),
                    age_s=age,
                    range_m=float(item.range_m),
                    bearing_rad=float(item.bearing_rad),
                    position_valid=bool(item.position_valid),
                )
            )
        return PerceptionSnapshot(
            valid=True,
            coverage_complete=bool(msg.coverage_complete),
            contacts=tuple(contents),
        )

    def _aim_snapshot(self):
        msg = self._aim
        if (
            msg is None
            or self._aim_at is None
            or not self._fresh(msg.header.stamp)
            or msg.source_version != 1
            or not msg.valid
        ):
            return AimSnapshot()
        transit = self._transit_age(msg.header.stamp)
        age = (
            float(msg.target_age_s) + transit
            if float(msg.target_age_s) >= 0.0
            else float(msg.target_age_s)
        )
        return AimSnapshot(
            valid=True,
            target_id=int(msg.target_id),
            tracking=bool(msg.tracking),
            aim_ready=bool(msg.aim_ready),
            fire_solution_valid=bool(msg.fire_solution_valid),
            target_age_s=age,
            target_confidence=float(msg.target_confidence),
            target_range_m=float(msg.target_range_m),
            heat_blocked=bool(msg.heat_blocked),
        )

    def _tick(self):
        snapshot = evaluate(
            self._match_snapshot(),
            self._perception_snapshot(),
            self._aim_snapshot(),
            self._cfg,
        )
        base_threat = False
        tunnel_required = False
        tunnel_route_confirmed = False
        pursue_valid = False
        pursue_target_id = 0
        pursue_target_x_m = 0.0
        pursue_target_y_m = 0.0
        if (
            self._strategy is not None
            and self._strategy_at is not None
            and self._fresh(self._strategy.header.stamp)
            and self._strategy.source_version == 1
            and self._strategy.valid
        ):
            base_threat = bool(self._strategy.base_threat)
            tunnel_required = bool(self._strategy.tunnel_required)
            tunnel_route_confirmed = bool(self._strategy.tunnel_route_confirmed)
            pursue_valid = bool(self._strategy.pursue_valid)
            pursue_target_id = int(self._strategy.pursue_target_id)
            pursue_target_x_m = float(self._strategy.pursue_target_x_m)
            pursue_target_y_m = float(self._strategy.pursue_target_y_m)
        out = TacticalState()
        out.header.stamp = self.get_clock().now().to_msg()
        out.header.frame_id = self._strategy.header.frame_id if pursue_valid else "map"
        out.source_version = 1
        out.valid = snapshot.valid
        out.match_active = snapshot.match_active
        out.alive = snapshot.alive
        out.hp_ratio = snapshot.hp_ratio
        out.ammo_remaining = snapshot.ammo_remaining
        out.at_supply = snapshot.at_supply
        out.supply_available = snapshot.supply_available
        out.base_threat = base_threat
        out.target_tracking = snapshot.target_tracking
        out.target_age_s = snapshot.target_age_s
        out.target_confidence = snapshot.target_confidence
        out.target_range_m = snapshot.target_range_m
        out.ally_in_line_of_fire = snapshot.ally_in_line_of_fire
        out.aim_ready = snapshot.aim_ready
        out.fire_solution_valid = snapshot.fire_solution_valid
        out.heat_blocked = snapshot.heat_blocked
        out.operator_goal_valid = False
        out.operator_goal_age_s = 0.0
        out.tunnel_required = tunnel_required
        out.tunnel_route_confirmed = tunnel_route_confirmed
        out.pursue_valid = pursue_valid
        out.pursue_target_id = pursue_target_id
        out.pursue_target_x_m = pursue_target_x_m
        out.pursue_target_y_m = pursue_target_y_m
        self._pub.publish(out)


def main():
    rclpy.init()
    node = TacticalInputAdapter()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()

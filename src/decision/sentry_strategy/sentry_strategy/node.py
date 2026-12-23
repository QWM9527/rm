"""ROS 2 adapter for the autonomous strategy policy."""

import json
import math
import time

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.time import Time
from tf2_ros import Buffer, TransformException, TransformListener

from sentry_interfaces.msg import (
    MatchState,
    PerceptionContact,
    PerceptionContacts,
    SafetyStatus,
    StrategyState,
)

from .logic import (
    FRIEND,
    ENEMY,
    GOAL_PHASES,
    UNKNOWN,
    ContactSnapshot,
    MatchSnapshot,
    PerceptionSnapshot,
    StrategyConfig,
    evaluate,
)

TUNNEL_ACTIVE_STATES = (
    "APPROACH_TUNNEL",
    "ALIGN",
    "FOLD_WHILE_MOVING",
    "STOP_AND_FOLD",
    "VERIFY_FOLDED",
    "PASS_TUNNEL",
    "EXIT_AND_UNFOLD",
    "VERIFY_READY",
)
TUNNEL_PASSED_STATES = ("PASS_TUNNEL", "EXIT_AND_UNFOLD", "VERIFY_READY")


def _parse_json(raw, label):
    try:
        return json.loads(raw)
    except (TypeError, ValueError) as error:
        raise ValueError(f"{label} must be valid JSON") from error


def _parse_points(raw):
    value = _parse_json(raw, "defended_points_json")
    if not isinstance(value, list):
        raise ValueError("defended_points_json must be a list of [x, y]")
    points = []
    for item in value:
        if not isinstance(item, (list, tuple)) or len(item) != 2:
            raise ValueError("each defended point must be [x, y]")
        try:
            x, y = float(item[0]), float(item[1])
        except (TypeError, ValueError) as error:
            raise ValueError("each defended point must be numeric") from error
        if not (math.isfinite(x) and math.isfinite(y)):
            raise ValueError("defended points must be finite")
        points.append((x, y))
    return tuple(points)


def _parse_routes(raw, label):
    value = _parse_json(raw, label)
    if not isinstance(value, list) or not all(isinstance(item, str) for item in value):
        raise ValueError(f"{label} must be a list of route-key strings")
    return tuple(value)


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
        defended_points = _parse_points(
            str(self.declare_parameter("defended_points_json", "[]").value)
        )
        threat_radius = float(
            self.declare_parameter("base_threat_radius_m", 1.5).value
        )
        required_routes = _parse_routes(
            str(
                self.declare_parameter("tunnel_required_routes_json", "[]").value
            ),
            "tunnel_required_routes_json",
        )
        confirmed_routes = _parse_routes(
            str(
                self.declare_parameter("tunnel_confirmed_routes_json", "[]").value
            ),
            "tunnel_confirmed_routes_json",
        )
        self._map_frame = str(self.declare_parameter("map_frame", "map").value)
        self._perception_frame = str(
            self.declare_parameter("perception_frame", "base_link").value
        )
        self._robot_frame = str(
            self.declare_parameter("robot_frame", "base_link").value
        )
        self._pursue_enabled = bool(
            self.declare_parameter("pursue_enabled", False).value
        )
        self._chase_leash_m = float(
            self.declare_parameter("chase_leash_m", 3.0).value
        )
        self._chase_max_target_range_m = float(
            self.declare_parameter("chase_max_target_range_m", 8.0).value
        )
        self._chase_max_duration_s = float(
            self.declare_parameter("chase_max_duration_s", 8.0).value
        )
        self._target_lost_timeout_s = float(
            self.declare_parameter("target_lost_timeout_s", 0.5).value
        )
        self._pursue_stop_distance_m = float(
            self.declare_parameter("pursue_stop_distance_m", 1.0).value
        )
        if (
            not all(map(math.isfinite, (
                self._timeout_s, age_max, margin, lead_threshold, threat_radius,
                self._chase_leash_m, self._chase_max_target_range_m,
                self._chase_max_duration_s, self._target_lost_timeout_s,
                self._pursue_stop_distance_m,
            )))
            or self._timeout_s <= 0
            or age_max <= 0
            or margin < 0
            or lead_threshold < 0
            or threat_radius <= 0
            or self._chase_leash_m <= 0
            or self._chase_max_target_range_m <= 0
            or self._chase_max_duration_s <= 0
            or self._target_lost_timeout_s < 0
            or self._pursue_stop_distance_m < 0
        ):
            raise ValueError("invalid strategy input/limit parameters")
        if not 0.0 <= confidence <= 1.0:
            raise ValueError("perception_confidence_min must be in [0, 1]")
        if not self._map_frame or not self._perception_frame or not self._robot_frame:
            raise ValueError(
                "map_frame, perception_frame and robot_frame must be non-empty"
            )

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
            defended_points=defended_points,
            base_threat_radius_m=threat_radius,
            tunnel_required_routes=required_routes,
            tunnel_confirmed_routes=confirmed_routes,
        )

        self._match = None
        self._match_at = None
        self._contacts = None
        self._contacts_at = None
        self._safety = None
        self._safety_at = None
        self._tunnel_active_route = None
        self._tunnel_pass_seen = False
        self._tunnel_done_route = None
        self._pursue_target_id = None
        self._pursue_anchor = None
        self._pursue_started_at = None
        self._pursue_cooldown_until = 0.0
        self._tf_buffer = Buffer()
        self._tf_listener = TransformListener(self._tf_buffer, self)
        self.create_subscription(MatchState, "match/state", self._on_match, 10)
        self.create_subscription(
            PerceptionContacts, "perception/contacts", self._on_contacts, 10
        )
        self.create_subscription(SafetyStatus, "safety/status", self._on_safety, 10)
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

    def _on_safety(self, msg):
        self._safety = msg
        self._safety_at = self.get_clock().now()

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
        transit_age = max(
            0.0,
            (self.get_clock().now() - Time.from_msg(msg.header.stamp)).nanoseconds
            * 1e-9,
        )
        frame = str(msg.header.frame_id) or getattr(
            self, "_perception_frame", "base_link"
        )
        transform = None
        needs_transform = any(
            item.position_valid
            and math.isfinite(float(item.relative_x_m))
            and math.isfinite(float(item.relative_y_m))
            for item in msg.contacts
        )
        try:
            if needs_transform and frame != self._map_frame:
                transform = self._tf_buffer.lookup_transform(
                    self._map_frame, frame, Time.from_msg(msg.header.stamp)
                )
        except TransformException:
            transform = None
        contents = []
        for item in msg.contacts:
            if item.classification == PerceptionContact.CLASS_FRIEND:
                classification = FRIEND
            elif item.classification == PerceptionContact.CLASS_ENEMY:
                classification = ENEMY
            else:
                classification = UNKNOWN
            map_x = 0.0
            map_y = 0.0
            map_valid = False
            if (
                item.position_valid
                and math.isfinite(float(item.relative_x_m))
                and math.isfinite(float(item.relative_y_m))
            ):
                x = float(item.relative_x_m)
                y = float(item.relative_y_m)
                if frame == self._map_frame:
                    map_x, map_y, map_valid = x, y, True
                elif transform is not None:
                    q = transform.transform.rotation
                    norm = math.sqrt(q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w)
                    if norm > 0.0:
                        qx, qy, qz, qw = q.x / norm, q.y / norm, q.z / norm, q.w / norm
                        xr = (
                            (1.0 - 2.0 * (qy * qy + qz * qz)) * x
                            + 2.0 * (qx * qy - qz * qw) * y
                        )
                        yr = (
                            2.0 * (qx * qy + qz * qw) * x
                            + (1.0 - 2.0 * (qx * qx + qz * qz)) * y
                        )
                        map_x = xr + transform.transform.translation.x
                        map_y = yr + transform.transform.translation.y
                        map_valid = True
            contents.append(
                ContactSnapshot(
                    contact_id=int(item.id),
                    classification=classification,
                    confidence=float(item.confidence),
                    age_s=(
                        float(item.age_s) + transit_age
                        if float(item.age_s) >= 0
                        else float(item.age_s)
                    ),
                    map_x_m=map_x,
                    map_y_m=map_y,
                    map_position_valid=map_valid,
                )
            )
        return PerceptionSnapshot(
            valid=True,
            coverage_complete=bool(msg.coverage_complete),
            contacts=tuple(contents),
        )

    def _robot_pose(self):
        try:
            transform = self._tf_buffer.lookup_transform(
                self._map_frame, self._robot_frame, Time()
            )
        except TransformException:
            return None
        return (
            float(transform.transform.translation.x),
            float(transform.transform.translation.y),
        )

    def _clear_pursuit(self):
        self._pursue_target_id = None
        self._pursue_anchor = None
        self._pursue_started_at = None

    def _update_pursuit(self, match, perception, decision, tunnel_required):
        if (
            not self._pursue_enabled
            or not decision.valid
            or not match.valid
            or not match.match_active
            or match.paused
            or not match.alive
            or decision.phase not in GOAL_PHASES
            or not decision.local_superiority_ok
            or decision.base_threat
            or tunnel_required
            or not perception.valid
            or not perception.coverage_complete
        ):
            self._clear_pursuit()
            return None
        robot = self._robot_pose()
        if robot is None:
            self._clear_pursuit()
            return None

        eligible = {}
        for contact in perception.contacts:
            if contact.classification != ENEMY:
                continue
            if not (
                self._cfg.perception_confidence_min
                <= contact.confidence
                <= 1.0
            ):
                continue
            if not (
                0.0 <= contact.age_s <= self._cfg.perception_age_max_s
            ):
                continue
            if (
                not contact.map_position_valid
                or not math.isfinite(contact.map_x_m)
                or not math.isfinite(contact.map_y_m)
            ):
                continue
            if (
                math.hypot(robot[0] - contact.map_x_m, robot[1] - contact.map_y_m)
                > self._chase_max_target_range_m
            ):
                continue
            if (
                math.hypot(robot[0] - contact.map_x_m, robot[1] - contact.map_y_m)
                <= self._pursue_stop_distance_m
            ):
                continue
            eligible[contact.contact_id] = (contact.map_x_m, contact.map_y_m)

        now = time.monotonic()
        if self._pursue_target_id is not None:
            target = eligible.get(self._pursue_target_id)
            valid = (
                target is not None
                and self._pursue_anchor is not None
                and self._pursue_started_at is not None
                and now - self._pursue_started_at
                <= self._chase_max_duration_s
                and math.hypot(
                    robot[0] - self._pursue_anchor[0],
                    robot[1] - self._pursue_anchor[1],
                )
                <= self._chase_leash_m
            )
            if not valid:
                self._clear_pursuit()
                self._pursue_cooldown_until = (
                    now + self._target_lost_timeout_s
                )
                return None
            return (
                self._pursue_target_id,
                target[0],
                target[1],
            )

        if now < self._pursue_cooldown_until:
            return None
        candidates = [
            (
                math.hypot(robot[0] - x, robot[1] - y),
                contact_id,
                x,
                y,
            )
            for contact_id, (x, y) in eligible.items()
        ]
        candidates = [
            item for item in candidates if item[0] <= self._chase_leash_m
        ]
        if not candidates:
            return None
        _, contact_id, x, y = min(candidates)
        self._pursue_target_id = contact_id
        self._pursue_anchor = robot
        self._pursue_started_at = now
        return contact_id, x, y

    def _tick(self):
        match = self._match_snapshot()
        perception = self._perception_snapshot()
        decision = evaluate(match, perception, self._cfg)
        safety_state = None
        if (
            self._safety is not None
            and self._safety_at is not None
            and self._fresh(self._safety.header.stamp)
            and self._safety.source_version == 1
        ):
            safety_state = str(self._safety.state)
        tunnel_required = decision.tunnel_required
        route_key = decision.strategy_goal_route_key
        if not decision.tunnel_required:
            self._tunnel_active_route = None
            self._tunnel_pass_seen = False
            self._tunnel_done_route = None
        else:
            if (
                self._tunnel_done_route is not None
                and self._tunnel_done_route != route_key
            ):
                self._tunnel_done_route = None
                self._tunnel_active_route = None
                self._tunnel_pass_seen = False
            if self._tunnel_done_route == route_key:
                tunnel_required = False
            if safety_state in TUNNEL_ACTIVE_STATES and tunnel_required:
                if self._tunnel_active_route is None:
                    self._tunnel_active_route = route_key
                if safety_state in TUNNEL_PASSED_STATES:
                    self._tunnel_pass_seen = True
            elif safety_state == "NORMAL" and self._tunnel_active_route is not None:
                if self._tunnel_pass_seen:
                    self._tunnel_done_route = self._tunnel_active_route
                self._tunnel_active_route = None
                self._tunnel_pass_seen = False
                if self._tunnel_done_route == route_key:
                    tunnel_required = False
        tunnel_confirmed = bool(tunnel_required and decision.tunnel_route_confirmed)
        pursuit = self._update_pursuit(
            match, perception, decision, tunnel_required
        )
        out = StrategyState()
        out.header.stamp = self.get_clock().now().to_msg()
        out.header.frame_id = self._map_frame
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
        out.base_threat = decision.base_threat
        out.tunnel_required = tunnel_required
        out.tunnel_route_confirmed = tunnel_confirmed
        out.pursue_valid = pursuit is not None
        if pursuit is not None:
            out.pursue_target_id = pursuit[0]
            out.pursue_target_x_m = pursuit[1]
            out.pursue_target_y_m = pursuit[2]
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

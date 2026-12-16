"""Pure autonomous strategy policy.

This module deliberately has no ROS imports so the phase/control-degree and
perception-count rules can be unit-tested without a runtime.
"""

from dataclasses import dataclass
import math

AGGRESSIVE = "AGGRESSIVE"
BALANCED = "BALANCED"
DEFENSIVE = "DEFENSIVE"
POSTURES = (AGGRESSIVE, BALANCED, DEFENSIVE)

FRIEND = "FRIEND"
ENEMY = "ENEMY"
UNKNOWN = "UNKNOWN"

KNOWN_PHASES = ("PREP", "EARLY", "MID", "LATE", "END", "PAUSED", "ENDED")
GOAL_PHASES = ("EARLY", "MID", "LATE", "END")


@dataclass(frozen=True)
class MatchSnapshot:
    valid: bool = False
    match_active: bool = False
    paused: bool = False
    phase: str = ""
    time_remaining_s: float = 0.0
    own_control_degree: float = 0.0
    enemy_control_degree: float = 0.0
    alive: bool = False
    hp_ratio: float = 0.0
    ammo_remaining: int = 0
    at_supply: bool = False
    supply_available: bool = False


@dataclass(frozen=True)
class ContactSnapshot:
    contact_id: int = 0
    classification: str = UNKNOWN
    confidence: float = 0.0
    age_s: float = 0.0
    map_x_m: float = 0.0
    map_y_m: float = 0.0
    map_position_valid: bool = False


@dataclass(frozen=True)
class PerceptionSnapshot:
    valid: bool = False
    coverage_complete: bool = False
    contacts: tuple = ()


@dataclass(frozen=True)
class StrategyConfig:
    aggressive_enabled: bool = True
    aggressive_route_key: str = "STRATEGY_GOAL"
    balanced_route_key: str = ""
    defensive_route_key: str = ""
    control_degree_lead_threshold: float = 0.0
    perception_confidence_min: float = 0.7
    perception_age_max_s: float = 0.5
    local_superiority_margin: int = 0
    defended_points: tuple = ()
    base_threat_radius_m: float = 1.5
    tunnel_required_routes: tuple = ()
    tunnel_confirmed_routes: tuple = ()


@dataclass(frozen=True)
class StrategyDecision:
    valid: bool
    phase: str
    posture: str
    strategy_goal_valid: bool
    strategy_goal_route_key: str
    local_enemy_count: int
    local_friend_count: int
    local_superiority_ok: bool
    reason: str
    base_threat: bool = False
    tunnel_required: bool = False
    tunnel_route_confirmed: bool = False


def _finite(value):
    return isinstance(value, (int, float)) and math.isfinite(float(value))


def evaluate(match, perception=None, config=None):
    """Choose posture and optional route goal from referee and camera inputs.

    The function is intentionally deterministic and side-effect free. It never
    contacts a controller; callers still enforce safety, localization, fleet
    and weapon interlocks.
    """

    cfg = config or StrategyConfig()
    perception = perception or PerceptionSnapshot()
    phase = (match.phase or "").strip().upper()
    phase_known = phase in KNOWN_PHASES

    usable = bool(perception.valid and perception.coverage_complete)
    enemies = 0
    friends = 0
    accepted_enemies = []
    if perception.valid:
        for contact in perception.contacts:
            if contact.classification not in (FRIEND, ENEMY):
                continue
            if not _finite(contact.confidence):
                continue
            if not cfg.perception_confidence_min <= contact.confidence <= 1.0:
                continue
            if not _finite(contact.age_s):
                continue
            if not 0.0 <= contact.age_s <= cfg.perception_age_max_s:
                continue
            if contact.classification == ENEMY:
                accepted_enemies.append(contact)
                if usable:
                    enemies += 1
            elif usable:
                friends += 1
    local_superiority_ok = bool(
        usable and enemies <= friends + 1 + cfg.local_superiority_margin
    )
    base_threat = False
    if match.valid and perception.valid and cfg.defended_points:
        for contact in accepted_enemies:
            if (
                not contact.map_position_valid
                or not _finite(contact.map_x_m)
                or not _finite(contact.map_y_m)
            ):
                continue
            if any(
                math.hypot(contact.map_x_m - point[0], contact.map_y_m - point[1])
                <= cfg.base_threat_radius_m
                for point in cfg.defended_points
            ):
                base_threat = True
                break
    local_text = (
        f"local usable={usable}, enemy={enemies}, friend={friends}, "
        f"superiority_ok={local_superiority_ok}, base_threat={base_threat}"
    )

    if not match.valid:
        return StrategyDecision(
            False, phase, BALANCED, False, "", enemies, friends,
            local_superiority_ok, f"match state unavailable; {local_text}"
        )
    if not match.match_active or match.paused or not match.alive:
        reason = "not playing"
        return StrategyDecision(
            True, phase, BALANCED, False, "", enemies, friends,
            local_superiority_ok, f"{reason}; {local_text}", base_threat=base_threat
        )
    if not phase_known or phase in ("PREP", "PAUSED", "ENDED"):
        reason = "phase has no active strategy"
        return StrategyDecision(
            True, phase, BALANCED, False, "", enemies, friends,
            local_superiority_ok, f"{reason}; {local_text}", base_threat=base_threat
        )

    if not cfg.aggressive_enabled:
        posture = BALANCED
    elif phase in ("EARLY", "MID"):
        posture = AGGRESSIVE
    else:  # LATE / END
        if _finite(match.own_control_degree) and _finite(match.enemy_control_degree):
            lead = match.own_control_degree - match.enemy_control_degree
            posture = DEFENSIVE if lead > cfg.control_degree_lead_threshold else AGGRESSIVE
        else:
            posture = BALANCED

    # Only a complete camera coverage may trigger a defensive downgrade.
    if posture == AGGRESSIVE and usable and not local_superiority_ok:
        posture = DEFENSIVE

    route = {
        AGGRESSIVE: cfg.aggressive_route_key,
        BALANCED: cfg.balanced_route_key,
        DEFENSIVE: cfg.defensive_route_key,
    }[posture]
    goal_valid = bool(
        route
        and phase in GOAL_PHASES
        and match.match_active
        and not match.paused
        and match.alive
    )
    tunnel_required = bool(goal_valid and route in cfg.tunnel_required_routes)
    tunnel_route_confirmed = bool(
        tunnel_required and route in cfg.tunnel_confirmed_routes
    )
    reason = f"phase={phase}, posture={posture}, base_threat={base_threat}; {local_text}"
    return StrategyDecision(
        True,
        phase,
        posture,
        goal_valid,
        route if goal_valid else "",
        enemies,
        friends,
        local_superiority_ok,
        reason,
        base_threat=base_threat,
        tunnel_required=tunnel_required,
        tunnel_route_confirmed=tunnel_route_confirmed,
    )

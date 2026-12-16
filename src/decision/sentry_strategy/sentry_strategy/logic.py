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
    classification: str = UNKNOWN
    confidence: float = 0.0
    age_s: float = 0.0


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
    if usable:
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
                enemies += 1
            else:
                friends += 1
    local_superiority_ok = bool(
        usable and enemies <= friends + 1 + cfg.local_superiority_margin
    )
    local_text = (
        f"local usable={usable}, enemy={enemies}, friend={friends}, "
        f"superiority_ok={local_superiority_ok}"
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
            local_superiority_ok, f"{reason}; {local_text}"
        )
    if not phase_known or phase in ("PREP", "PAUSED", "ENDED"):
        reason = "phase has no active strategy"
        return StrategyDecision(
            True, phase, BALANCED, False, "", enemies, friends,
            local_superiority_ok, f"{reason}; {local_text}"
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
    reason = f"phase={phase}, posture={posture}; {local_text}"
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
    )

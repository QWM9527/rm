"""Pure tactical-input handoff from P0 contracts to V0.1 TacticalState fields.

No ROS imports; tests can exercise the target-classification and line-of-fire
rules without a runtime. All outputs remain subject to the safety FSM and the
tactical tree's own gates.
"""

from dataclasses import dataclass
import math

FRIEND = "FRIEND"
ENEMY = "ENEMY"
UNKNOWN = "UNKNOWN"


@dataclass(frozen=True)
class MatchSnapshot:
    valid: bool = False
    match_active: bool = False
    alive: bool = False
    hp_ratio: float = 0.0
    ammo_remaining: int = 0
    at_supply: bool = False
    supply_available: bool = False


@dataclass(frozen=True)
class ContactSnapshot:
    id: int = 0
    classification: str = UNKNOWN
    confidence: float = 0.0
    age_s: float = 0.0
    range_m: float = 0.0
    bearing_rad: float = 0.0
    position_valid: bool = False


@dataclass(frozen=True)
class PerceptionSnapshot:
    valid: bool = False
    coverage_complete: bool = False
    contacts: tuple = ()


@dataclass(frozen=True)
class AimSnapshot:
    valid: bool = False
    target_id: int = 0
    tracking: bool = False
    aim_ready: bool = False
    fire_solution_valid: bool = False
    target_age_s: float = 0.0
    target_confidence: float = 0.0
    target_range_m: float = 0.0
    heat_blocked: bool = True


@dataclass(frozen=True)
class InputConfig:
    perception_confidence_min: float = 0.7
    perception_age_max_s: float = 0.5
    target_confidence_min: float = 0.7
    ally_fire_cone_rad: float = 0.15
    ally_fire_range_margin_m: float = 0.5


@dataclass(frozen=True)
class TacticalInputSnapshot:
    valid: bool
    match_active: bool
    alive: bool
    hp_ratio: float
    ammo_remaining: int
    at_supply: bool
    supply_available: bool
    target_tracking: bool
    target_age_s: float
    target_confidence: float
    target_range_m: float
    ally_in_line_of_fire: bool
    aim_ready: bool
    fire_solution_valid: bool
    heat_blocked: bool


def _finite(value):
    return isinstance(value, (int, float)) and math.isfinite(float(value))


def _angle_difference(a, b):
    return abs(math.atan2(math.sin(a - b), math.cos(a - b)))


def evaluate(match, perception=None, aim=None, config=None):
    """Return the TacticalState handoff fields for the current inputs.

    A target is admitted only when the self-aim target ID matches a currently
    classified ENEMY contact (no conflicting class for that ID). Missing
    perception or incomplete coverage never authorizes fire.
    """

    cfg = config or InputConfig()
    perception = perception or PerceptionSnapshot()
    aim = aim or AimSnapshot()
    valid = bool(match.valid)
    blocked = True
    target = None
    target_age = 0.0
    target_confidence = 0.0
    target_range = 0.0
    aim_ready = False
    fire_solution_valid = False
    heat_blocked = True

    if valid and perception.valid and aim.valid and aim.tracking:
        matches = [c for c in perception.contacts if c.id == aim.target_id]
        if matches and all(c.classification == ENEMY for c in matches):
            accepted = []
            for contact in matches:
                if not _finite(contact.confidence) or not cfg.perception_confidence_min <= contact.confidence <= 1.0:
                    continue
                if not _finite(contact.age_s) or not 0.0 <= contact.age_s <= cfg.perception_age_max_s:
                    continue
                accepted.append(contact)
            if accepted:
                aim_ok = (
                    _finite(aim.target_confidence)
                    and cfg.target_confidence_min <= aim.target_confidence <= 1.0
                    and _finite(aim.target_age_s)
                    and aim.target_age_s >= 0.0
                    and _finite(aim.target_range_m)
                    and aim.target_range_m > 0.0
                )
                if aim_ok:
                    target = max(accepted, key=lambda c: c.confidence)
                    target_age = max(aim.target_age_s, target.age_s)
                    target_confidence = min(aim.target_confidence, target.confidence)
                    target_range = aim.target_range_m
                    aim_ready = bool(aim.aim_ready)
                    fire_solution_valid = bool(aim.fire_solution_valid)
                    heat_blocked = bool(aim.heat_blocked)
                    blocked = not (
                        perception.coverage_complete
                        and target.position_valid
                        and _finite(target.bearing_rad)
                        and _finite(target.range_m)
                        and target.range_m > 0.0
                    )
                    if not blocked:
                        for contact in perception.contacts:
                            if contact.classification not in (FRIEND, UNKNOWN):
                                continue
                            if (
                                not contact.position_valid
                                or not _finite(contact.range_m)
                                or not _finite(contact.bearing_rad)
                                or contact.range_m <= 0.0
                            ):
                                blocked = True
                                break
                            if (
                                _angle_difference(contact.bearing_rad, target.bearing_rad)
                                <= cfg.ally_fire_cone_rad
                                and contact.range_m
                                <= target_range + cfg.ally_fire_range_margin_m
                            ):
                                blocked = True
                                break

    if target is None:
        aim_ready = False
        fire_solution_valid = False
        heat_blocked = True if not aim.valid else bool(aim.heat_blocked)
        blocked = True

    return TacticalInputSnapshot(
        valid=valid,
        match_active=bool(match.match_active),
        alive=bool(match.alive),
        hp_ratio=float(match.hp_ratio),
        ammo_remaining=int(match.ammo_remaining),
        at_supply=bool(match.at_supply),
        supply_available=bool(match.supply_available),
        target_tracking=target is not None,
        target_age_s=target_age,
        target_confidence=target_confidence,
        target_range_m=target_range,
        ally_in_line_of_fire=blocked,
        aim_ready=aim_ready,
        fire_solution_valid=fire_solution_valid,
        heat_blocked=heat_blocked,
    )

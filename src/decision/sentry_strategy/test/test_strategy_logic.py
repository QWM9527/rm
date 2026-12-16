import math

from sentry_strategy.logic import (
    AGGRESSIVE,
    BALANCED,
    DEFENSIVE,
    ContactSnapshot,
    MatchSnapshot,
    PerceptionSnapshot,
    StrategyConfig,
    evaluate,
)


def match(**overrides):
    data = dict(
        valid=True,
        match_active=True,
        paused=False,
        phase="EARLY",
        time_remaining_s=240.0,
        own_control_degree=10.0,
        enemy_control_degree=8.0,
        alive=True,
        hp_ratio=1.0,
        ammo_remaining=100,
        at_supply=False,
        supply_available=True,
    )
    data.update(overrides)
    return MatchSnapshot(**data)


def perception(*contacts, valid=True, coverage_complete=True):
    return PerceptionSnapshot(
        valid=valid,
        coverage_complete=coverage_complete,
        contacts=tuple(contacts),
    )


def contact(classification, confidence=0.9, age_s=0.1):
    return ContactSnapshot(
        classification=classification, confidence=confidence, age_s=age_s
    )


def test_early_phase_defaults_to_aggressive_goal():
    decision = evaluate(match())
    assert decision.valid
    assert decision.posture == AGGRESSIVE
    assert decision.strategy_goal_valid
    assert decision.strategy_goal_route_key == "STRATEGY_GOAL"


def test_late_lead_is_defensive_and_no_unconfigured_route_goal():
    decision = evaluate(match(
        phase="LATE", own_control_degree=20.0, enemy_control_degree=10.0
    ))
    assert decision.posture == DEFENSIVE
    assert not decision.strategy_goal_valid
    assert decision.strategy_goal_route_key == ""


def test_late_tie_or_behind_is_aggressive():
    for own, enemy in ((10.0, 10.0), (8.0, 11.0)):
        decision = evaluate(match(
            phase="LATE", own_control_degree=own, enemy_control_degree=enemy
        ))
        assert decision.posture == AGGRESSIVE


def test_missing_control_degree_is_balanced():
    decision = evaluate(match(
        phase="LATE",
        own_control_degree=math.nan,
        enemy_control_degree=math.nan,
        )
    )
    assert decision.posture == BALANCED
    assert not decision.strategy_goal_valid


def test_missing_or_inactive_match_produces_no_goal():
    for state in (
        match(valid=False),
        match(match_active=False),
        match(paused=True),
        match(alive=False),
        match(phase="PREP"),
        match(phase="UNKNOWN"),
    ):
        decision = evaluate(state)
        assert not decision.strategy_goal_valid


def test_aggressive_can_be_disabled_but_configured_balanced_route_works():
    cfg = StrategyConfig(
        aggressive_enabled=False, balanced_route_key="BALANCED_CONTROL"
    )
    decision = evaluate(match(phase="MID"), config=cfg)
    assert decision.posture == BALANCED
    assert decision.strategy_goal_valid
    assert decision.strategy_goal_route_key == "BALANCED_CONTROL"


def test_local_disadvantage_downgrades_aggressive_posture():
    contacts = perception(
        contact("ENEMY"), contact("ENEMY"), contact("ENEMY"), contact("FRIEND")
    )
    decision = evaluate(match(phase="MID"), contacts)
    assert decision.local_enemy_count == 3
    assert decision.local_friend_count == 1
    assert not decision.local_superiority_ok
    assert decision.posture == DEFENSIVE


def test_incomplete_coverage_does_not_use_counts():
    contacts = perception(
        contact("ENEMY"), contact("ENEMY"), coverage_complete=False
    )
    decision = evaluate(match(phase="MID"), contacts)
    assert decision.local_enemy_count == 0
    assert decision.local_friend_count == 0
    assert not decision.local_superiority_ok
    assert decision.posture == AGGRESSIVE


def test_low_confidence_and_stale_contacts_are_filtered():
    contacts = perception(
        contact("ENEMY", confidence=0.2),
        contact("ENEMY", age_s=2.0),
    )
    decision = evaluate(match(phase="MID"), contacts)
    assert decision.local_enemy_count == 0


def test_invalid_confidences_do_not_change_posture():
    for confidence in (-1.0, 1.01, math.inf, math.nan):
        result = evaluate(match(), perception(contact('ENEMY', confidence), contact('ENEMY', confidence)))
        assert result.local_enemy_count == 0
        assert result.posture == AGGRESSIVE

from sentry_input.logic import (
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


def match():
    return MatchSnapshot(
        valid=True,
        match_active=True,
        alive=True,
        hp_ratio=0.8,
        ammo_remaining=60,
        at_supply=False,
        supply_available=True,
    )


def contact(
    id=7,
    classification=ENEMY,
    confidence=0.9,
    age_s=0.1,
    range_m=3.0,
    bearing_rad=0.0,
    position_valid=True,
):
    return ContactSnapshot(
        id=id,
        classification=classification,
        confidence=confidence,
        age_s=age_s,
        range_m=range_m,
        bearing_rad=bearing_rad,
        position_valid=position_valid,
    )


def perception(*contacts, valid=True, coverage_complete=True):
    return PerceptionSnapshot(
        valid=valid, coverage_complete=coverage_complete, contacts=tuple(contacts)
    )


def aim(**overrides):
    data = dict(
        valid=True,
        target_id=7,
        tracking=True,
        aim_ready=True,
        fire_solution_valid=True,
        target_age_s=0.1,
        target_confidence=0.9,
        target_range_m=3.0,
        heat_blocked=False,
    )
    data.update(overrides)
    return AimSnapshot(**data)


def test_target_handoff_with_clear_line_of_fire():
    result = evaluate(match(), perception(contact()), aim())
    assert result.valid
    assert result.target_tracking
    assert result.target_age_s == 0.1
    assert result.target_confidence == 0.9
    assert result.target_range_m == 3.0
    assert not result.ally_in_line_of_fire
    assert result.aim_ready and result.fire_solution_valid


def test_friend_in_line_of_fire_blocks_fire():
    result = evaluate(
        match(),
        perception(contact(), contact(
            id=8, classification=FRIEND, range_m=1.5, bearing_rad=0.05
        )),
        aim(),
    )
    assert result.target_tracking
    assert result.ally_in_line_of_fire


def test_friend_outside_cone_or_behind_target_does_not_block():
    for friend in (
        contact(id=8, classification=FRIEND, range_m=1.5, bearing_rad=1.0),
        contact(id=8, classification=FRIEND, range_m=5.0, bearing_rad=0.05),
    ):
        result = evaluate(match(), perception(contact(), friend), aim())
        assert not result.ally_in_line_of_fire, friend


def test_unknown_in_line_of_fire_blocks_fire():
    result = evaluate(
        match(),
        perception(contact(), contact(
            id=9, classification=UNKNOWN, range_m=2.0, bearing_rad=0.1
        )),
        aim(),
    )
    assert result.ally_in_line_of_fire


def test_incomplete_camera_coverage_blocks_fire():
    result = evaluate(
        match(), perception(contact(), coverage_complete=False), aim()
    )
    assert result.target_tracking
    assert result.ally_in_line_of_fire


def test_missing_or_conflicting_target_class_blocks_target():
    for contacts in (
        (),
        (contact(classification=FRIEND),),
        (contact(classification=UNKNOWN),),
        (contact(), contact(classification=FRIEND)),
    ):
        result = evaluate(match(), perception(*contacts), aim())
        assert not result.target_tracking
        assert result.ally_in_line_of_fire
        assert not result.aim_ready and not result.fire_solution_valid


def test_low_confidence_or_stale_target_contact_is_rejected():
    for target in (
        contact(confidence=0.2),
        contact(age_s=1.0),
        contact(confidence=1.2),
        contact(confidence=float("nan")),
    ):
        result = evaluate(match(), perception(target), aim())
        assert not result.target_tracking


def test_aim_confidence_age_and_range_validation():
    for invalid in (
        aim(target_confidence=0.2),
        aim(target_confidence=1.1),
        aim(target_age_s=-0.1),
        aim(target_age_s=float("nan")),
        aim(target_range_m=0.0),
        aim(target_range_m=float("inf")),
    ):
        result = evaluate(match(), perception(contact()), invalid)
        assert not result.target_tracking


def test_target_age_and_confidence_combine_aim_and_contact():
    result = evaluate(
        match(),
        perception(contact(confidence=0.8, age_s=0.2)),
        aim(target_confidence=0.9, target_age_s=0.1),
    )
    assert result.target_age_s == 0.2
    assert result.target_confidence == 0.8


def test_missing_target_geometry_blocks_fire():
    result = evaluate(
        match(), perception(contact(position_valid=False)), aim()
    )
    assert result.target_tracking
    assert result.ally_in_line_of_fire


def test_fire_solution_flags_require_confirmed_target():
    result = evaluate(match(), perception(contact(classification=FRIEND)), aim())
    assert not result.aim_ready and not result.fire_solution_valid


def test_invalid_match_state_fails_closed():
    result = evaluate(MatchSnapshot(valid=False), perception(contact()), aim())
    assert not result.valid
    assert not result.target_tracking
    assert result.ally_in_line_of_fire

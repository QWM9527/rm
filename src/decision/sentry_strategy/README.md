# sentry_strategy

Autonomous strategy adapter for the RMUL 3v3 sentry. It consumes referee and
perception contracts and publishes a strategy-layer state; it is not an
operator interface and never commands the chassis or weapon directly.

## Inputs and output

- `/match/state` (`sentry_interfaces/MatchState`): phase, time, control degree,
  own HP/ammo/supply state.
- `/perception/contacts` (`sentry_interfaces/PerceptionContacts`): camera
  `FRIEND/ENEMY/UNKNOWN` contacts, confidence, age and coverage completeness.
- `/strategy/state` (`sentry_interfaces/StrategyState`): normalized phase,
  posture, strategy goal route key, local counts and diagnostics.

The adapter selects `AGGRESSIVE` by default for `EARLY/MID`, uses
`control_degree` in `LATE/END`, and downgrades to `DEFENSIVE` when complete
camera coverage shows a local disadvantage. A route key is emitted only when
that posture has a configured route; the navigation executor must still
confirm that route exists and obey all safety gates.

## Run

```bash
ros2 run sentry_strategy strategy_adapter \
  --ros-args --params-file src/decision/sentry_strategy/config/strategy.yaml
```

The default `aggressive_route_key` is `STRATEGY_GOAL`; it must be present in
the active navigation route configuration. Motion and fire permission remain
controlled by the existing safety chain and `TacticalIntent`.

The phase/control-degree policy is unit-tested in `test/test_strategy_logic.py`.
Real referee/vision publishers and hardware bridges are still external
integration work.

# sentry_strategy

Autonomous strategy adapter for the RMUL 3v3 sentry. It consumes referee and
perception contracts and publishes a strategy-layer state; it is not an
operator interface and never commands the chassis or weapon directly.

## Inputs and output

- `/match/state` (`sentry_interfaces/MatchState`): phase, time, control degree,
  own HP/ammo/supply state.
- `/perception/contacts` (`sentry_interfaces/PerceptionContacts`): camera
  `FRIEND/ENEMY/UNKNOWN` contacts, confidence, age and coverage completeness.
- `/safety/status` (`sentry_interfaces/SafetyStatus`): tunnel state progress
  used to clear a tunnel requirement after a successful passage.
- `/strategy/state` (`sentry_interfaces/StrategyState`): normalized phase,
  posture, strategy goal route key, base threat, tunnel requirement, bounded
  PURSUE target fields, local counts and diagnostics.

The adapter selects `AGGRESSIVE` by default for `EARLY/MID`, uses
`control_degree` in `LATE/END`, and downgrades to `DEFENSIVE` when complete
camera coverage shows a local disadvantage. A route key is emitted only when
that posture has a configured route; the navigation executor must still
confirm that route exists and obey all safety gates.

Base threat is computed by transforming positioned `ENEMY` contacts into the
map frame (TF `map_frame` ← contact `header.frame_id`) and comparing them with
`defended_points_json` within `base_threat_radius_m`. Contacts without valid
position/TF do not trigger it.

Tunnel decisions use `tunnel_required_routes_json` and
`tunnel_confirmed_routes_json`. The current confirmation is a pre-match route
flag, not a live route-planner answer; the safety FSM and tunnel executor still
own all entry/clearance interlocks. Once `SafetyStatus` shows a pass sequence
and returns to `NORMAL`, the current route's requirement is cleared.

Bounded PURSUE is disabled by default. With `pursue_enabled=true`, the adapter
selects the nearest confirmed map-positioned `ENEMY` only when coverage is
complete, local superiority holds, the base is not threatened, no tunnel
requirement is active, and the target is within the initial leash. The first
robot pose is kept as the chase anchor; `chase_leash_m`,
`chase_max_target_range_m`, `chase_max_duration_s` and an anchor-based leash
bound the chase, and target loss clears the selection with a
`target_lost_timeout_s` reacquire cooldown. The dynamic navigation executor is
not part of this package yet; `TacticalIntent` carries the target id/pose.

## Run

```bash
ros2 run sentry_strategy strategy_adapter \
  --ros-args --params-file src/decision/sentry_strategy/config/strategy.yaml
```

The default `aggressive_route_key` is `STRATEGY_GOAL`; it must be present in
the active navigation route configuration. Motion and fire permission remain
controlled by the existing safety chain and `TacticalIntent`.

The phase/control-degree, base-threat, tunnel-route and completion-latch rules
are covered by `test/test_strategy_logic.py`; the ROS smoke tests also cover
TF threat detection, tunnel completion and bounded PURSUE selection. Live
route-planner confirmation, dynamic PURSUE execution, real referee/vision
publishers, TF calibration and hardware bridges remain external integration
work.

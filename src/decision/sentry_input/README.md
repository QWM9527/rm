# sentry_input

ROS 2 handoff from the P0 contracts to the existing V0.1 `TacticalState`:

- consumes `/match/state`, `/perception/contacts` and `/vision/aim_status`;
- copies the strategy-owned `base_threat`, `tunnel_required`,
  `tunnel_route_confirmed` and `pursue_*` target fields from `/strategy/state`
  when that input is fresh;
- publishes `/tactical/state`;
- admits a self-aim target only when its `target_id` matches a fresh
  classified `ENEMY` contact with no conflicting class;
- derives `ally_in_line_of_fire` conservatively from camera contacts and
  coverage completeness.

If the strategy input is absent or stale, `base_threat`, tunnel and pursue
fields fail closed to `false`; all operator-goal fields remain `false` in match
mode.
The adapter does not command motion or fire; all permissions remain with the
safety FSM and `tactical_tree`.

```bash
ros2 run sentry_input tactical_input_adapter \
  --ros-args --params-file src/decision/sentry_input/config/input.yaml
```

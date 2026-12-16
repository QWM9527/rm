# sentry_input

ROS 2 handoff from the P0 contracts to the existing V0.1 `TacticalState`:

- consumes `/match/state`, `/perception/contacts` and `/vision/aim_status`;
- publishes `/tactical/state`;
- admits a self-aim target only when its `target_id` matches a fresh
  classified `ENEMY` contact with no conflicting class;
- derives `ally_in_line_of_fire` conservatively from camera contacts and
  coverage completeness.

`base_threat`, `tunnel_required`, and all operator-goal fields are fail-closed
(`false`) until the strategy/route layers add those decisions. The adapter
does not command motion or fire; all permissions remain with the safety FSM
and `tactical_tree`.

```bash
ros2 run sentry_input tactical_input_adapter \
  --ros-args --params-file src/decision/sentry_input/config/input.yaml
```

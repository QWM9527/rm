# decision

任务状态机和导航目标调度。

- `sentry_decision`：行为树任务意图，消费 `TacticalState` 与 `StrategyState`。
- `sentry_strategy`：阶段/控制度→姿态与战略目标，输出 `StrategyState`。
- `sentry_input`：把裁判/感知/自瞄契约交接为 `TacticalState`。

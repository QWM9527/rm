#!/usr/bin/env bash
# A bounded single-goal simulation test. Never use this relay on a real robot.
set -eo pipefail
cd "$(dirname "$0")/.."
if [[ $# -lt 2 ]]; then echo '用法: bash scripts/sim_nav_goal.sh X Y [--yaw 弧度] [--timeout 秒]' >&2; exit 2; fi
source scripts/use_sim_nav.sh
exec 9>"${TMPDIR:-/tmp}/rm_sentry_sim_nav_goal.lock"
flock -n 9 || { echo '已有仿真导航目标正在执行。' >&2; exit 1; }
if timeout 8 ros2 node list --no-daemon 2>/dev/null | rg -qx '/sim_navigation_gate'; then
  echo '已有仿真速度门控在运行；请先结束它，避免重复发布速度。' >&2; exit 1
fi
python3 src/simulation/rm_sentry_sim/scripts/sim_navigation_gate.py --ros-args -p max_seconds:=180.0 -p max_distance:=0.7 &
sim_nav_gate_pid=$!
cleanup() {
  kill -TERM "$sim_nav_gate_pid" 2>/dev/null || true
  wait "$sim_nav_gate_pid" 2>/dev/null || true
}
trap cleanup EXIT INT TERM
python3 scripts/sim_nav_goal.py "$@"

#!/usr/bin/env bash
# Run visible patrol once in the already-running Gazebo/navigation scene.
set -eo pipefail
cd "$(dirname "$0")/.."
source scripts/use_sim_nav.sh
export GZ_PARTITION="${GZ_PARTITION:-rm_navigation_robot}"
export PYTHONPATH="$PWD/src/hardware/rm_sentry_control:${PYTHONPATH:-}"
exec 9>"${TMPDIR:-/tmp}/rm_sentry_sim_nav_goal.lock"
flock -n 9 || { echo '已有导航演示运行。'; exit 1; }
gz service -s /gui/move_to --reqtype gz.msgs.StringMsg --reptype gz.msgs.Boolean --timeout 3000 --req 'data: "sentry_four_wheel"' || true
python3 src/simulation/rm_sentry_sim/scripts/sim_navigation_gate.py --ros-args -p max_seconds:=240.0 -p max_distance:=1.5 &
sim_demo_gate=$!
trap 'kill -INT "$sim_demo_gate" 2>/dev/null || true; wait "$sim_demo_gate" 2>/dev/null || true' EXIT
python3 scripts/verify_sim_patrol.py

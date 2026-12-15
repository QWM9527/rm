#!/usr/bin/env bash
# Isolated Gazebo-only test; emits synthetic health and localization inputs.
set -eo pipefail
cd "$(dirname "$0")/.."
source /opt/ros/jazzy/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID=96
export GZ_PARTITION=rm_tunnel_isolated
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
sim_tunnel_marker=$(mktemp)
trap 'rm -f "$sim_tunnel_marker"' EXIT
ros2 launch rm_sentry_sim synthetic_tunnel_fsm.launch.py "$@"
python3 - "$sim_tunnel_marker" <<'PY'
import json,sys
from pathlib import Path
marker=Path(sys.argv[1]).stat().st_mtime_ns
files=[p for p in (Path.home()/'rm/sim_maps').glob('synthetic_tunnel_fsm_*.json') if p.stat().st_mtime_ns>=marker]
if not files:raise SystemExit('No test result was saved')
path=max(files,key=lambda p:p.stat().st_mtime_ns);report=json.loads(path.read_text())
print(f"Test result: {report.get('status')} ({path})")
if report.get('status')!='passed':raise SystemExit(1)
PY

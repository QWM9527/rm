#!/usr/bin/env bash
set -euo pipefail
repo=$(cd "$(dirname "$0")/../.." && pwd)
# Explicit default selects the verified static bag, never an arbitrary newest capture.
bag=${1:-$HOME/robomaster/runtime/humble/pointlio-static-20261210T013652Z/raw_bag}
test -f "$bag/metadata.yaml"
kind=${2:-static}
case "$kind" in static|motion) ;; *) echo 'Replay kind must be static or motion'; exit 2 ;; esac
session=$(dirname "$bag")
out="$HOME/robomaster/runtime/humble/pointlio-replay-$(date -u +%Y%m%dT%H%M%SZ)"
mkdir -p "$out"
echo "Replay inputs: $bag; outputs: $out"
podman run --rm --name sentry-pointlio-replay --network=host --userns=keep-id --cap-drop=all --security-opt=no-new-privileges -e HOME=/tmp/replay-home -e REPLAY_KIND="$kind" -e ROS_DOMAIN_ID=119 -e ROS_LOCALHOST_ONLY=1 -e RMW_IMPLEMENTATION=rmw_cyclonedds_cpp -v "$repo:/workspaces/sentry:ro" -v "$bag:/recording:ro" -v "$session:/recording_session:ro" -v "$out:/artifacts:rw" localhost/rm-sentry-pointlio:dev bash -c 'mkdir -p "$HOME"; source /opt/ros/humble/setup.bash; source /opt/livox_ws/install/setup.bash; source /opt/pointlio_ws/install/setup.bash; python3 /workspaces/sentry/deploy/industrial/check_pointlio_replay.py' | tee "$out/check.log"

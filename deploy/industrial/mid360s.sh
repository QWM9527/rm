#!/usr/bin/env bash
set -euo pipefail
repo=$(cd "$(dirname "$0")/../.." && pwd)
config="$HOME/robomaster/assets/calibration/MID360s-industrial.json"
logs="$HOME/robomaster/runtime/humble"
image=localhost/rm-sentry-mid360s:dev
name=sentry-mid360s-validation
mkdir -p "$logs" "$(dirname "$config")"
if [ ! -f "$config" ]; then cp "$repo/deploy/industrial/MID360s-industrial.json" "$config"; fi
podman image exists "$image" || { echo "Build the pinned Mid360S image first"; exit 1; }
ip -4 addr show dev enp3s0 | grep -q 'inet 192.168.1.50/' || { echo 'Configure dedicated Ethernet first'; exit 1; }
if ss -lun | grep -Eq ':(56101|56201|56301|56401)[[:space:]]'; then echo 'Livox UDP ports already bound; stop the existing driver first'; exit 1; fi
if podman container exists "$name"; then echo 'Validation container already exists; inspect before starting another'; exit 1; fi
options=(--network=host --userns=keep-id --cap-drop=all --security-opt=no-new-privileges -e HOME=/tmp/livox-home -e ROS_DOMAIN_ID=117 -e ROS_LOCALHOST_ONLY=1 -e RMW_IMPLEMENTATION=rmw_cyclonedds_cpp)
podman run --rm -d --name "$name" "${options[@]}" -v "$config:/config/MID360s.json:ro" "$image" bash -c 'mkdir -p "$HOME"; source /opt/ros/humble/setup.bash; source /opt/livox_ws/install/setup.bash; exec ros2 run livox_ros_driver2 livox_ros_driver2_node --ros-args -p user_config_path:=/config/MID360s.json -p xfer_format:=1 -p multi_topic:=0 -p publish_freq:=10.0 -p frame_id:=front_mid360' >/dev/null
cleanup() {
  podman logs "$name" > "$logs/mid360s-driver.log" 2>&1 || true
  podman stop -t 5 "$name" >/dev/null 2>&1 || true
}
trap cleanup EXIT INT TERM
sleep 3
podman run --rm "${options[@]}" -v "$repo:/workspaces/sentry:ro" "$image" bash -c 'mkdir -p "$HOME"; source /opt/ros/humble/setup.bash; source /opt/livox_ws/install/setup.bash; python3 /workspaces/sentry/deploy/industrial/check_mid360s.py' | tee "$logs/mid360s-raw-check.json"

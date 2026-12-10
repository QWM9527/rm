#!/usr/bin/env bash
set -euo pipefail
repo=$(cd "$(dirname "$0")/../.." && pwd)
image=localhost/rm-sentry-pointlio:dev
config="$HOME/robomaster/assets/calibration/MID360s-industrial.json"
logs="$HOME/robomaster/runtime/humble"
driver=sentry-pointlio-motion-driver
lio=sentry-pointlio-motion-lio
recorder=sentry-pointlio-motion-recorder
run_dir="$logs/pointlio-motion-$(date -u +%Y%m%dT%H%M%SZ)"
mkdir -p "$run_dir"
echo "MOTION_DIRECTORY=$run_dir"
ip -4 addr show dev enp3s0 | grep -q "inet 192.168.1.50/" || { echo "Dedicated lidar network is not ready"; exit 1; }
podman image exists "$image"
test -f "$config"
mkdir -p "$logs"
if ss -lun | grep -Eq ':(56101|56201|56301|56401)[[:space:]]'; then echo 'Livox UDP port already bound'; exit 1; fi
for name in "$driver" "$lio" "$recorder"; do
  if podman container exists "$name"; then echo "Container exists: $name; inspect before retry"; exit 1; fi
done
options=(--network=host --userns=keep-id --cap-drop=all --security-opt=no-new-privileges -e HOME=/tmp/lio-home -e ROS_DOMAIN_ID=120 -e ROS_LOCALHOST_ONLY=1 -e RMW_IMPLEMENTATION=rmw_cyclonedds_cpp)
cleanup() {
  for name in "$recorder" "$lio" "$driver"; do
    podman logs "$name" > "$run_dir/$name.log" 2>&1 || true
    podman stop -t 10 "$name" >/dev/null 2>&1 || true
    podman rm "$name" >/dev/null 2>&1 || true
  done
}
trap cleanup EXIT INT TERM
podman run -d --stop-signal=SIGINT --name "$driver" "${options[@]}" -v "$config:/config/MID360s.json:ro" "$image" bash -c 'mkdir -p "$HOME"; source /opt/ros/humble/setup.bash; source /opt/livox_ws/install/setup.bash; exec ros2 run livox_ros_driver2 livox_ros_driver2_node --ros-args -p user_config_path:=/config/MID360s.json -p xfer_format:=1 -p publish_freq:=10.0 -p frame_id:=front_mid360' >/dev/null
podman run -d --stop-signal=SIGINT --name "$lio" "${options[@]}" -v "$repo:/workspaces/sentry:ro" "$image" bash -c 'mkdir -p "$HOME"; source /opt/ros/humble/setup.bash; source /opt/livox_ws/install/setup.bash; source /opt/pointlio_ws/install/setup.bash; exec ros2 run point_lio pointlio_mapping --ros-args --params-file /workspaces/sentry/deploy/industrial/pointlio-static.yaml' >/dev/null
podman run -d --stop-signal=SIGINT --name "$recorder" "${options[@]}" -v "$run_dir:/recordings:rw" "$image" bash -c 'mkdir -p "$HOME"; source /opt/ros/humble/setup.bash; source /opt/livox_ws/install/setup.bash; exec ros2 bag record -o /recordings/raw_bag /livox/lidar /livox/imu /aft_mapped_to_init /cloud_registered' >/dev/null
podman run --rm "${options[@]}" -v "$repo:/workspaces/sentry:ro" -v "$run_dir:/artifacts:rw" "$image" bash -c 'mkdir -p "$HOME"; source /opt/ros/humble/setup.bash; python3 /workspaces/sentry/deploy/industrial/check_pointlio_motion.py' | tee "$run_dir/check.log"

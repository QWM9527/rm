#!/usr/bin/env bash
# Start the lightweight robot from any terminal without manual ROS setup.
set -eo pipefail
sim_robot_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
exec 9>"${XDG_RUNTIME_DIR:-/tmp}/rm_navigation_robot-${UID}.lock"
if ! flock -n 9; then
  echo "简化机器人已经启动，请使用现有 Gazebo 窗口。" >&2
  exit 1
fi
source /opt/ros/jazzy/setup.bash
source "$sim_robot_root/install/setup.bash"
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export GZ_PARTITION="${GZ_PARTITION:-rm_navigation_robot}"
exec ros2 launch rm_sentry_sim navigation_robot.launch.py "$@"

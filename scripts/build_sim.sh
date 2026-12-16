#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")/.."
if [[ ! -f /opt/ros/jazzy/setup.bash ]]; then
  echo '未找到 ROS 2 Jazzy。请先在系统终端运行 sudo bash scripts/install_jazzy.sh' >&2
  exit 1
fi
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-up-to rm_sentry_sim sentry_strategy sentry_input

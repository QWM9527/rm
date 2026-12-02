#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")/.."
source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-select rm_sentry_control
source install/setup.bash
python3 -m pytest src/hardware/rm_sentry_control/test -q
colcon test --packages-select rm_sentry_control --event-handlers console_direct+
colcon test-result --verbose

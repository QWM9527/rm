#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")/.."
source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-up-to rm_sentry_control sentry_decision sentry_strategy sentry_input
source install/setup.bash
python3 -m pytest src/hardware/rm_sentry_control/test -q
colcon test --packages-up-to rm_sentry_control sentry_decision sentry_strategy sentry_input --event-handlers console_direct+
colcon test-result --verbose

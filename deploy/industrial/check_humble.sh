#!/usr/bin/env bash
# Inside the isolated Humble container. Only builds/tests own packages; no motors or sensors.
set -eo pipefail
mkdir -p "$HOME"
source /opt/ros/humble/setup.bash
cd /artifacts
colcon --log-base /artifacts/log build --base-paths /workspaces/sentry/src --build-base /artifacts/build --install-base /artifacts/install --packages-up-to rm_sentry_control sentry_decision
source /artifacts/install/setup.bash
python3 -m pytest /workspaces/sentry/src/hardware/rm_sentry_control/test -q -p no:cacheprovider
colcon --log-base /artifacts/log test --base-paths /workspaces/sentry/src --build-base /artifacts/build --packages-up-to rm_sentry_control sentry_decision --event-handlers console_direct+
colcon test-result --test-result-base /artifacts/build --verbose
python3 /workspaces/sentry/scripts/smoke_ros.py
python3 /workspaces/sentry/scripts/smoke_safety.py
python3 /workspaces/sentry/scripts/smoke_plugins.py
python3 /workspaces/sentry/scripts/smoke_tactics.py

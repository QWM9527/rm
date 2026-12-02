#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")/.."
source /opt/ros/humble/setup.bash
mkdir -p external
vcs import external < dependencies.repos
git -C external/pb2025_sentry_nav submodule update --init --recursive
rosdep install --from-paths src external --ignore-src --rosdistro humble -y
colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release

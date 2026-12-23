#!/usr/bin/env bash
# Fetch and build the pinned upstream simulation modules without system changes.
set -eo pipefail
cd "$(dirname "$0")/.."
source scripts/use_sim_lio.sh
sim_nav_repo="$PWD/external/pb2025_sentry_nav"
sim_nav_commit=5b3241f980d5cee2a51d86b030bb9a08bf0b123a
if [[ ! -d "$sim_nav_repo/.git" ]]; then
  git clone --no-checkout https://github.com/SMBU-PolarBear-Robotics-Team/pb2025_sentry_nav.git "$sim_nav_repo"
  git -C "$sim_nav_repo" checkout --detach "$sim_nav_commit"
fi
[[ "$(git -C "$sim_nav_repo" rev-parse HEAD)" == "$sim_nav_commit" ]] || { echo '上游仓库版本不匹配，不自动修改。' >&2; exit 1; }
git -C "$sim_nav_repo" submodule update --init --recursive
gicp_patch="$PWD/scripts/sim_nav_support/gicp_scan.patch"
if ! git -C "$sim_nav_repo/small_gicp_relocalization" apply --reverse --check --quiet "$gicp_patch"; then
  git -C "$sim_nav_repo/small_gicp_relocalization" apply "$gicp_patch"
fi
terrain_patch="$PWD/scripts/sim_nav_support/terrain_shutdown.patch"
if ! git -C "$sim_nav_repo" apply --reverse --check --quiet "$terrain_patch"; then
  git -C "$sim_nav_repo" apply "$terrain_patch"
fi
sim_nav_patch="$PWD/scripts/sim_nav_support/pb_nav2_plugins_jazzy.patch"
if git -C "$sim_nav_repo/pb_nav2_plugins" apply --check "$sim_nav_patch"; then
  git -C "$sim_nav_repo/pb_nav2_plugins" apply "$sim_nav_patch"
elif ! git -C "$sim_nav_repo/pb_nav2_plugins" apply --reverse --check "$sim_nav_patch"; then
  echo 'Nav2 插件已有其他修改，请手动核对。' >&2; exit 1
fi
sim_nav_gicp="$PWD/external/sim_nav/small_gicp"
if [[ ! -d "$sim_nav_gicp/.git" ]]; then
  git clone https://github.com/koide3/small_gicp.git "$sim_nav_gicp"
  git -C "$sim_nav_gicp" checkout --detach a8f2a42d4e022d5afd0b815ee2e2acb7dd479519
fi
[[ "$(git -C "$sim_nav_gicp" rev-parse HEAD)" == a8f2a42d4e022d5afd0b815ee2e2acb7dd479519 ]] || { echo 'small_gicp 版本不匹配。' >&2; exit 1; }
colcon --log-base external/sim_nav/log build --base-paths "$sim_nav_repo" --build-base external/sim_nav/build --install-base external/sim_nav/install \
  --packages-select loam_interface sensor_scan_generation small_gicp_relocalization terrain_analysis terrain_analysis_ext pb_nav2_plugins \
  --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF "-DFETCHCONTENT_SOURCE_DIR_SMALL_GICP=$sim_nav_gicp" --parallel-workers 1
bash scripts/build_sim.sh

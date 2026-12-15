#!/usr/bin/env bash
# Source this only in a fresh shell, for the Jazzy simulation workspace.
if [[ "${BASH_SOURCE[0]}" == "$0" ]]; then echo '请用 source scripts/use_sim_nav.sh 加载。' >&2; exit 1; fi
sim_nav_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
source "$sim_nav_root/scripts/use_sim_lio.sh" || { unset sim_nav_root; return 1; }
# Simulation nodes all run on this host; avoid discovery changes from VPN/Wi-Fi.
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
for sim_nav_pkg in loam_interface sensor_scan_generation small_gicp_relocalization terrain_analysis terrain_analysis_ext pb_nav2_plugins; do
  sim_nav_prefix="$sim_nav_root/external/sim_nav/install/$sim_nav_pkg"
  if [[ ! -f "$sim_nav_prefix/share/$sim_nav_pkg/package.xml" ]]; then
    echo "缺少仿真导航包 $sim_nav_pkg，请先运行 bash scripts/prepare_sim_nav.sh" >&2
    unset sim_nav_root sim_nav_pkg sim_nav_prefix; return 1
  fi
  export AMENT_PREFIX_PATH="$sim_nav_prefix:$AMENT_PREFIX_PATH"
  export CMAKE_PREFIX_PATH="$sim_nav_prefix:${CMAKE_PREFIX_PATH:-}"
  export LD_LIBRARY_PATH="$sim_nav_prefix/lib:${LD_LIBRARY_PATH:-}"
done
unset sim_nav_root sim_nav_pkg sim_nav_prefix

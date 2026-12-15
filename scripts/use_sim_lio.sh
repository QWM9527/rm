#!/usr/bin/env bash
# Source this file in a fresh ROS 2 Jazzy terminal for simulation only.
if [[ "${BASH_SOURCE[0]}" == "$0" ]]; then echo '请用 source scripts/use_sim_lio.sh 加载。' >&2; exit 1; fi
sim_lio_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
if [[ ! -f "$sim_lio_root/external/sim_lio/ws/install/setup.bash" ]]; then
  echo '请先运行 bash scripts/prepare_sim_lio.sh' >&2; unset sim_lio_root; return 1
fi
source /opt/ros/jazzy/setup.bash
if [[ -d "$sim_lio_root/external/sim_lio/overlay/opt/ros/jazzy/share/pcl_ros" ]]; then
  sim_lio_prefix="$sim_lio_root/external/sim_lio/overlay/opt/ros/jazzy"
  export AMENT_PREFIX_PATH="$sim_lio_prefix:${AMENT_PREFIX_PATH:-}"
  export CMAKE_PREFIX_PATH="$sim_lio_prefix:${CMAKE_PREFIX_PATH:-}"
  export LD_LIBRARY_PATH="$sim_lio_prefix/lib:${LD_LIBRARY_PATH:-}"
  unset sim_lio_prefix
fi
source "$sim_lio_root/external/sim_lio/ws/install/setup.bash"
source "$sim_lio_root/install/setup.bash"
unset sim_lio_root

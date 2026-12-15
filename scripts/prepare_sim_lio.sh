#!/usr/bin/env bash
# Build Point-LIO in a separate simulation-only workspace, no root required.
set -eo pipefail
cd "$(dirname "$0")/.."
if [[ ! -f /opt/ros/jazzy/setup.bash ]]; then echo 'ROS 2 Jazzy not found' >&2; exit 1; fi
source /opt/ros/jazzy/setup.bash
work="$PWD/external/sim_lio"
mkdir -p "$work/debs" "$work/overlay" "$work/ws/src"
commit=e85e79558cf746f6699888a54285fe48b3b0ac71
source_dir="$work/ws/src/point_lio"
if [[ ! -e "$source_dir" ]]; then
  git clone https://github.com/SMBU-PolarBear-Robotics-Team/point_lio.git "$source_dir"
  git -C "$source_dir" checkout --detach "$commit"
  printf '%s\n' "$commit" > "$source_dir/.simulation_source_commit"
elif [[ ! -f "$source_dir/.simulation_source_commit" || $(cat "$source_dir/.simulation_source_commit") != "$commit" ]]; then
  echo "Existing Point-LIO source is not the expected version: $source_dir" >&2; exit 1
fi
if [[ ! -e "$work/ws/src/livox_ros_driver2" ]]; then
  cp -a scripts/sim_lio_support/livox_msgs "$work/ws/src/livox_ros_driver2"
fi
# This fallback only extracts a ROS package to the local workspace. It does not install system packages.
if [[ ! -f /opt/ros/jazzy/share/pcl_ros/package.xml ]]; then
  prefix="$work/overlay/opt/ros/jazzy"
  if [[ ! -f "$prefix/share/pcl_ros/package.xml" ]]; then
    filename=$(apt-cache show ros-jazzy-pcl-ros | awk '/^Filename: / {print $2; exit}')
    checksum=$(apt-cache show ros-jazzy-pcl-ros | awk '/^SHA256: / {print $2; exit}')
    if [[ -z "$filename" || -z "$checksum" ]]; then echo 'pcl_ros package metadata unavailable; update apt package lists' >&2; exit 1; fi
    deb="$work/debs/ros-jazzy-pcl-ros.deb"
    curl -fL --retry 2 "https://mirrors.tuna.tsinghua.edu.cn/ros2/ubuntu/$filename" -o "$deb"
    printf '%s  %s\n' "$checksum" "$deb" | sha256sum -c -
    dpkg-deb -x "$deb" "$work/overlay"
  fi
  export AMENT_PREFIX_PATH="$prefix:${AMENT_PREFIX_PATH:-}"
  export CMAKE_PREFIX_PATH="$prefix:${CMAKE_PREFIX_PATH:-}"
  export LD_LIBRARY_PATH="$prefix/lib:${LD_LIBRARY_PATH:-}"
fi
python3 scripts/sim_lio_support/patch_clock_reset.py "$source_dir"
cd "$work/ws"
colcon build --packages-up-to point_lio --cmake-args -DCMAKE_BUILD_TYPE=Release --parallel-workers 1

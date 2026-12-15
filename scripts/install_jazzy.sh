#!/usr/bin/env bash
# Run from a normal user terminal: sudo bash scripts/install_jazzy.sh
set -euo pipefail
if [[ $EUID -ne 0 ]]; then
  echo '请在系统终端运行：sudo bash scripts/install_jazzy.sh' >&2
  exit 1
fi
. /etc/os-release
if [[ ${ID:-} != ubuntu || ${VERSION_CODENAME:-} != noble ]]; then
  echo '此脚本仅支持 Ubuntu 24.04 (Noble)。' >&2
  exit 1
fi
export DEBIAN_FRONTEND=noninteractive
apt-get update
apt-get install -y curl ca-certificates python3
version=$(curl -fsSL https://api.github.com/repos/ros-infrastructure/ros-apt-source/releases/latest | python3 -c 'import json,sys; print(json.load(sys.stdin)["tag_name"])')
package=$(mktemp --suffix=.deb)
trap 'rm -f "$package"' EXIT
curl -fL "https://github.com/ros-infrastructure/ros-apt-source/releases/download/${version}/ros2-apt-source_${version}.noble_all.deb" -o "$package"
apt-get install -y "$package"
apt-get update
apt-get install -y ros-jazzy-desktop ros-jazzy-ros-gz ros-jazzy-navigation2 ros-jazzy-nav2-bringup python3-colcon-common-extensions python3-pytest python3-serial

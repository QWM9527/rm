#!/usr/bin/env bash
# Simulation-only keyboard control for the currently running /sim/cmd_vel bridge.
set -e
cd "$(dirname "$0")/.."
source /opt/ros/jazzy/setup.bash
source install/setup.bash
export GZ_PARTITION="${GZ_PARTITION:-rm_navigation_robot}"
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
exec python3 scripts/teleop_sim_keyboard.py --ros-args -r cmd_vel:=/sim/cmd_vel -p speed:=1.0 -p turn:=2.0

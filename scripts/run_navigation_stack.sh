#!/usr/bin/env bash
# Load every required navigation dependency before launching the stack.
set -eo pipefail
sim_stack_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$sim_stack_root"
source scripts/use_sim_nav.sh
export GZ_PARTITION="${GZ_PARTITION:-rm_navigation_robot}"
exec ros2 launch rm_sentry_sim navigation_sim_experimental.launch.py \
  truth_localization:=true \
  "pcd:=$sim_stack_root/sim_maps/sim_truth_3d_1797180979205357921.pcd" \
  "map:=$sim_stack_root/sim_maps/arena_projection_review_1797180979.yaml" "$@"

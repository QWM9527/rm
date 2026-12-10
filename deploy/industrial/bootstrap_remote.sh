#!/usr/bin/env bash
# Run as rm on the industrial PC after SSH identity and host key are verified.
set -euo pipefail
command -v git >/dev/null || { echo "Install git before provisioning"; exit 1; }
base="$HOME/robomaster"
repo="$base/sentry"
if [ -e "$repo" ]; then
  test -d "$repo/.git" || { echo "Existing path is not a Git checkout; leaving untouched"; exit 1; }
  origin=$(git -C "$repo" remote get-url origin)
  case "$origin" in
    https://github.com/QWM9527/rm.git|git@github.com:QWM9527/rm.git) ;;
    *) echo "Unexpected origin; leaving checkout untouched"; exit 1 ;;
  esac
else
  mkdir -p "$base"
  git clone https://github.com/QWM9527/rm.git "$repo"
fi
mkdir -p "$base/runtime/logs" "$base/runtime/bags" "$base/assets/maps" "$base/assets/calibration"
echo "Checkout (not pulled or reset): $repo"
git -C "$repo" status --short --branch
printf 'ROS installations: '
ls /opt/ros 2>/dev/null || true
printf '\nNo services, motor nodes or sudo changes were started.\n'

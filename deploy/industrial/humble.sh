#!/usr/bin/env bash
# Host runtime wrapper: no sudo, privileged devices or automatic robot startup.
set -euo pipefail
repo=$(cd "$(dirname "$0")/../.." && pwd)
image=localhost/rm-sentry-humble:dev
mode=${1:-check}
command -v podman >/dev/null || { echo "Missing podman. See deploy/industrial/RUNTIME.md"; exit 1; }
if [ -n "${SENTRY_PROXY:-}" ]; then
  export HTTP_PROXY="$SENTRY_PROXY" HTTPS_PROXY="$SENTRY_PROXY"
  export NO_PROXY=localhost,127.0.0.1,192.168.10.0/24
fi
case "$mode" in
 build)
  podman build --network=host -f "$repo/deploy/industrial/Containerfile.humble" -t "$image" "$repo/deploy/industrial"
  exit ;;
 check|shell) ;;
 *) echo "Usage: bash deploy/industrial/humble.sh {build|check|shell}"; exit 2 ;;
esac
podman image exists "$image" || { echo "Build the image first"; exit 1; }
artifacts="$HOME/robomaster/runtime/humble"
mkdir -p "$artifacts"
options=(--rm -e ROS_DOMAIN_ID=117 -e ROS_LOCALHOST_ONLY=1 -e HOME=/tmp/sentry-home -e CMAKE_BUILD_PARALLEL_LEVEL=2 -e MAKEFLAGS=-j2 --userns=keep-id --network=host --cap-drop=all --security-opt=no-new-privileges --pids-limit=2048 -v "$repo:/workspaces/sentry:ro" -v "$artifacts:/artifacts:rw" -w /artifacts)
if [ "$mode" = shell ]; then
  exec podman run -it "${options[@]}" "$image" bash -c 'mkdir -p "$HOME"; source /opt/ros/humble/setup.bash; if test -f /artifacts/install/setup.bash; then source /artifacts/install/setup.bash; fi; exec bash --norc -i'
fi
exec podman run "${options[@]}" "$image" bash /workspaces/sentry/deploy/industrial/check_humble.sh

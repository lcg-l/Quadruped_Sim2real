#!/usr/bin/env bash
# Start the ROS 2 deployment. bringup.py starts raw IMU, calibration and the
# motor controller in that order; calibration must succeed before actuation.
set -Eeuo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source "$SCRIPT_DIR/runtime_common.sh"

mkdir -p "$REPO_ROOT/.runtime"
printf '%s\n' "$$" > "$REPO_ROOT/.runtime/deploy.pid"
trap 'rm -f "$REPO_ROOT/.runtime/deploy.pid"' EXIT

exec ros2 launch quadruped_deploy deploy_ri_4438.launch.py \
  policy_root:="$POLICY_ROOT" policy_name:="$POLICY_NAME" "$@"

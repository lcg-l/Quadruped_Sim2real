#!/usr/bin/env bash
set -Eeuo pipefail
source "$(dirname "${BASH_SOURCE[0]}")/runtime_common.sh"
args=()
for arg in "$@"; do
  if [[ "$arg" == --once ]]; then args+=(once:=true); else args+=("$arg"); fi
done
exec ros2 launch quadruped_deploy feedback_ri_4530.launch.py \
  config_root:="$CONFIG_ROOT" robot_root:="$ROBOT_ROOT" policy_root:="$POLICY_ROOT" \
  policy_name:="$POLICY_NAME" robot_name:="$ROBOT_NAME" "${args[@]}"

#!/usr/bin/env bash
set -Eeuo pipefail
source "$(dirname "${BASH_SOURCE[0]}")/runtime_common.sh"
args=()
for arg in "$@"; do
  if [[ "$arg" == --once ]]; then args+=(--once); else args+=("$arg"); fi
done
command=(ros2 run quadruped_config hardware_tool feedback \
  --config-root "$CONFIG_ROOT" --robot-root "$ROBOT_ROOT" \
  --robot-name "$ROBOT_NAME")
exec "${command[@]}" "${args[@]}"

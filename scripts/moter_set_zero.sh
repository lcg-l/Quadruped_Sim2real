#!/usr/bin/env bash
# Set electrical zero only after placing the robot in the calibrated zero pose.
set -Eeuo pipefail
if [[ $# -gt 1 || ! "${1:--1}" =~ ^(-1|[0-9]|1[01])$ ]]; then
  echo "Usage: $0 [motor_index: -1 or 0..11]" >&2; exit 2
fi
MOTOR_INDEX="${1:--1}"
source "$(dirname "${BASH_SOURCE[0]}")/runtime_common.sh"
exec ros2 run quadruped_config hardware_tool set-zero \
  --config-root "$CONFIG_ROOT" --robot-root "$ROBOT_ROOT" \
  --robot-name "$ROBOT_NAME" --motor-index "$MOTOR_INDEX"

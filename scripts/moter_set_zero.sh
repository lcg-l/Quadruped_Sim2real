#!/usr/bin/env bash
# Set electrical zero only after placing the robot in the calibrated zero pose.
set -Eeuo pipefail
if [[ $# -gt 1 || ! "${1:--1}" =~ ^(-1|[0-9]|1[01])$ ]]; then
  echo "Usage: $0 [motor_index: -1 or 0..11]" >&2; exit 2
fi
MOTOR_INDEX="${1:--1}"
source "$(dirname "${BASH_SOURCE[0]}")/runtime_common.sh"
exec ros2 launch quadruped_deploy set_zero_ri_4530.launch.py \
  config_root:="$CONFIG_ROOT" robot_root:="$ROBOT_ROOT" policy_root:="$POLICY_ROOT" \
  policy_name:="$POLICY_NAME" robot_name:="$ROBOT_NAME" motor_index:="$MOTOR_INDEX"

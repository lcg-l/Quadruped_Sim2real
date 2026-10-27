#!/usr/bin/env bash
# Run the one-shot IMU calibration without starting the motor backend.
set -Eeuo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source "$SCRIPT_DIR/runtime_common.sh"
exec ros2 launch quadruped_deploy set_imu_zero.launch.py \
  policy_root:="$POLICY_ROOT" "$@"

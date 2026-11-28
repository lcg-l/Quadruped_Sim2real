#!/usr/bin/env bash
# 启动四足机器人 BLE GATT 服务。
set -Eeuo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "$SCRIPT_DIR/.." && pwd)"

[[ -f "$REPO_ROOT/install/setup.bash" ]] || {
  echo "ERROR: missing install/setup.bash; run ./scripts/build.sh first." >&2
  exit 1
}
if [[ -n "${ROS_DISTRO:-}" && "$ROS_DISTRO" != humble ]]; then
  echo "ERROR: open a clean terminal with ROS 2 Humble." >&2
  exit 1
fi
set +u
source "$REPO_ROOT/install/setup.bash"
set -u
[[ "${ROS_DISTRO:-}" == humble ]] || {
  echo "ERROR: this workspace was not built with ROS 2 Humble." >&2
  exit 1
}
cd "$REPO_ROOT"

PARAMS_FILE="$REPO_ROOT/install/quadruped_ble/share/quadruped_ble/config/ble.yaml"
[[ -f "$PARAMS_FILE" ]] || {
  echo "ERROR: missing BLE parameters: $PARAMS_FILE" >&2
  exit 1
}

exec ros2 run quadruped_ble quadruped_ble_node --ros-args --params-file "$PARAMS_FILE" "$@"

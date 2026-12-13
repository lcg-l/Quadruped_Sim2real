#!/usr/bin/env bash
# Start the ROS 2 deployment with the IMU driver and motor controller.
set -Eeuo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

if [[ "${1:-}" == "-h" || "${1:-}" == "--help" ]]; then
  cat <<'EOF'
Usage: ./scripts/deploy.sh [npu] [launch arguments...]

Examples:
  ./scripts/deploy.sh          # use NPU/RKNN
  ./scripts/deploy.sh npu      # explicit NPU/RKNN selection
  ./scripts/deploy.sh control_input:=ble  # use the mini-program BLE controller
EOF
  exit 0
fi

POLICY_BACKEND="npu"
case "${1:-}" in
  npu)
    shift
    ;;
  cpu)
    echo "ERROR: CPU/ONNX inference has been removed; only NPU/RKNN is supported." >&2
    exit 2
    ;;
esac
export SIM2REAL_POLICY_BACKEND="$POLICY_BACKEND"
source "$SCRIPT_DIR/runtime_common.sh"

mkdir -p "$REPO_ROOT/.runtime"
printf '%s\n' "$$" > "$REPO_ROOT/.runtime/deploy.pid"
trap 'rm -f "$REPO_ROOT/.runtime/deploy.pid"' EXIT

exec ros2 launch quadruped_deploy deploy.launch.py \
  config_root:="$CONFIG_ROOT" robot_root:="$ROBOT_ROOT" policy_root:="$POLICY_ROOT" \
  policy_name:="$POLICY_NAME" robot_name:="$ROBOT_NAME" \
  policy_backend:="$POLICY_BACKEND" "$@"

#!/usr/bin/env bash
# Start the ROS 2 deployment with the IMU driver and motor controller.
set -Eeuo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

if [[ "${1:-}" == "-h" || "${1:-}" == "--help" ]]; then
  cat <<'EOF'
Usage: ./scripts/deploy.sh [auto|cpu|npu] [launch arguments...]

Examples:
  ./scripts/deploy.sh          # RK: all NPU; Orin: blind CPU, visual GPU
  ./scripts/deploy.sh auto     # explicit platform-based selection
  ./scripts/deploy.sh cpu      # explicit CPU/ONNX selection
  ./scripts/deploy.sh npu      # explicit NPU/RKNN selection
EOF
  exit 0
fi

source "$SCRIPT_DIR/platform.sh"
TARGET_PLATFORM="$(sim2real_platform)"
POLICY_BACKEND="$(sim2real_policy_backend)"
VISION_POLICY_BACKEND="$(sim2real_vision_policy_backend)"
case "${1:-}" in
  auto)
    shift
    ;;
  npu)
    POLICY_BACKEND="npu"
    shift
    ;;
  cpu)
    POLICY_BACKEND="cpu"
    shift
    ;;
esac
if [[ "$POLICY_BACKEND" != cpu && "$POLICY_BACKEND" != npu ]]; then
  echo "ERROR: unable to identify RK3588 or NVIDIA Orin; specify cpu or npu explicitly." >&2
  exit 2
fi
if [[ "$VISION_POLICY_BACKEND" != gpu && "$VISION_POLICY_BACKEND" != npu ]]; then
  echo "ERROR: unable to select the visual policy accelerator for this platform." >&2
  exit 2
fi
if [[ "$TARGET_PLATFORM" != rk3588 && "$TARGET_PLATFORM" != orin ]]; then
  echo "ERROR: unable to identify RK3588 or NVIDIA Orin; set SIM2REAL_PLATFORM explicitly." >&2
  exit 2
fi
export SIM2REAL_PLATFORM="$TARGET_PLATFORM"
export SIM2REAL_POLICY_BACKEND="$POLICY_BACKEND"
export SIM2REAL_VISION_POLICY_BACKEND="$VISION_POLICY_BACKEND"
source "$SCRIPT_DIR/runtime_common.sh"

if [[ "$TARGET_PLATFORM" == orin ]]; then
  INSTALLED_ONNXRUNTIME_ROOT="$REPO_ROOT/install/onnx_runtime"
  sim2real_validate_orin_onnxruntime "$INSTALLED_ONNXRUNTIME_ROOT" 1.31.1 || {
    echo "Rebuild the workspace against the new Orin runtime before deployment." >&2
    exit 1
  }
fi

mkdir -p "$REPO_ROOT/.runtime"
printf '%s\n' "$$" > "$REPO_ROOT/.runtime/deploy.pid"
trap 'rm -f "$REPO_ROOT/.runtime/deploy.pid"' EXIT

exec ros2 launch quadruped_deploy deploy.launch.py \
  config_root:="$CONFIG_ROOT" robot_root:="$ROBOT_ROOT" policy_root:="$POLICY_ROOT" \
  policy_name:="$POLICY_NAME" robot_name:="$ROBOT_NAME" \
  platform:="$TARGET_PLATFORM" \
  policy_backend:="$POLICY_BACKEND" \
  vision_policy_backend:="$VISION_POLICY_BACKEND" "$@"

#!/usr/bin/env bash
set -euo pipefail

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"

PT_PATH="$ROOT_DIR/policy.pt"
ONNX_PATH="$ROOT_DIR/policy.onnx"
RKNN_PATH="$ROOT_DIR/src/quadruped_deploy/policy/policy_htdw_4438_himloco.rknn"
NUM_SINGLE_OBS=45
FRAME_STACK=6
NUM_ACTIONS=12
TARGET="rk3588s"
QUANTIZE=0
SKIP_VERIFY=0

usage() {
  cat <<EOF
Usage: $(basename "$0") [options]

Options:
  -p, --pt PATH               Input .pt path (default: $PT_PATH)
  -o, --onnx PATH             Output .onnx path (default: $ONNX_PATH)
  -r, --rknn PATH             Output .rknn path (default: $RKNN_PATH)
      --num-single-obs N      Single obs dim (default: $NUM_SINGLE_OBS)
      --frame-stack N         Frame stack count (default: $FRAME_STACK)
      --num-actions N         Expected action dim (default: $NUM_ACTIONS)
      --target NAME           RK target (default: $TARGET)
      --quantize              Enable RKNN quantization
      --skip-verify           Skip ONNX checker
  -h, --help                  Show this help
EOF
}

while [[ $# -gt 0 ]]; do
  case "$1" in
    -p|--pt)
      PT_PATH="$2"
      shift 2
      ;;
    -o|--onnx)
      ONNX_PATH="$2"
      shift 2
      ;;
    -r|--rknn)
      RKNN_PATH="$2"
      shift 2
      ;;
    --num-single-obs)
      NUM_SINGLE_OBS="$2"
      shift 2
      ;;
    --frame-stack)
      FRAME_STACK="$2"
      shift 2
      ;;
    --num-actions)
      NUM_ACTIONS="$2"
      shift 2
      ;;
    --target)
      TARGET="$2"
      shift 2
      ;;
    --quantize)
      QUANTIZE=1
      shift
      ;;
    --skip-verify)
      SKIP_VERIFY=1
      shift
      ;;
    -h|--help)
      usage
      exit 0
      ;;
    *)
      echo "Unknown option: $1"
      usage
      exit 1
      ;;
  esac
done

PYTHON_BIN="${PYTHON_BIN:-python3}"

PT_TO_ONNX_SCRIPT="$ROOT_DIR/tools/model_convert/pt2onnx.py"
ONNX_TO_RKNN_SCRIPT="$ROOT_DIR/tools/model_convert/onnx2rknn.py"

if [[ ! -f "$PT_TO_ONNX_SCRIPT" || ! -f "$ONNX_TO_RKNN_SCRIPT" ]]; then
  echo "Error: converter scripts not found under tools/model_convert"
  exit 1
fi

mkdir -p "$(dirname "$ONNX_PATH")"
mkdir -p "$(dirname "$RKNN_PATH")"

PT_TO_ONNX_ARGS=(
  --pt "$PT_PATH"
  --onnx "$ONNX_PATH"
  --num-single-obs "$NUM_SINGLE_OBS"
  --frame-stack "$FRAME_STACK"
  --num-actions "$NUM_ACTIONS"
)

if [[ "$SKIP_VERIFY" -eq 1 ]]; then
  PT_TO_ONNX_ARGS+=(--skip-verify)
fi

ONNX_TO_RKNN_ARGS=(
  --onnx "$ONNX_PATH"
  --rknn "$RKNN_PATH"
  --target "$TARGET"
  --num-single-obs "$NUM_SINGLE_OBS"
  --frame-stack "$FRAME_STACK"
)

if [[ "$QUANTIZE" -eq 1 ]]; then
  ONNX_TO_RKNN_ARGS+=(--quantize)
fi

echo "[1/2] PT -> ONNX"
"$PYTHON_BIN" "$PT_TO_ONNX_SCRIPT" "${PT_TO_ONNX_ARGS[@]}"

echo "[2/2] ONNX -> RKNN"
"$PYTHON_BIN" "$ONNX_TO_RKNN_SCRIPT" "${ONNX_TO_RKNN_ARGS[@]}"

echo
echo "Done"
echo "ONNX: $ONNX_PATH"
echo "RKNN: $RKNN_PATH"
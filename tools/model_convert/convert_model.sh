#!/usr/bin/env bash
set -euo pipefail

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"

DEFAULT_POLICY_DIR="${DREAMWAQ_POLICY_DIR:-$ROOT_DIR/../DreamWaQ/legged_gym/logs/rough_ri_4438/exported/policies}"
POLICY_DIR="$DEFAULT_POLICY_DIR"
ONNX_PATH="$ROOT_DIR/tools/model_convert/artifacts/dreamwaq_ri_4438.onnx"
RKNN_PATH="$ROOT_DIR/src/quadruped_deploy/policy/dreamwaq_ri_4438.rknn"
TARGET="rk3588s"
QUANTIZE=0
DATASET=""
SKIP_VERIFY=0

usage() {
  cat <<EOF
Usage: $(basename "$0") [options]

Convert the current DreamWaQ ri_4438 policy bundle:
  exported/policies -> fused ONNX -> RKNN

Options:
  -p, --policy-dir PATH  DreamWaQ exported policy directory
                         (default: $POLICY_DIR)
  -o, --onnx PATH        Output ONNX path (default: $ONNX_PATH)
  -r, --rknn PATH        Output RKNN path (default: $RKNN_PATH)
      --target NAME      RK target (default: $TARGET)
      --quantize         Enable RKNN quantization
      --dataset PATH     RKNN calibration dataset list
      --skip-verify      Skip ONNX checker
  -h, --help             Show this help

The generated RKNN graph has one float input of 225 values (5 history frames
of 45 observations) and one float output of 12 actions.
EOF
}

while [[ $# -gt 0 ]]; do
  case "$1" in
    -p|--policy-dir)
      POLICY_DIR="$2"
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
    --target)
      TARGET="$2"
      shift 2
      ;;
    --quantize)
      QUANTIZE=1
      shift
      ;;
    --dataset)
      DATASET="$2"
      shift 2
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
POLICY_TO_ONNX="$ROOT_DIR/tools/model_convert/dreamwaq2onnx.py"
ONNX_TO_RKNN="$ROOT_DIR/tools/model_convert/onnx2rknn.py"

if [[ ! -f "$POLICY_TO_ONNX" || ! -f "$ONNX_TO_RKNN" ]]; then
  echo "Error: converter scripts not found under tools/model_convert"
  exit 1
fi

mkdir -p "$(dirname "$ONNX_PATH")"
mkdir -p "$(dirname "$RKNN_PATH")"

POLICY_TO_ONNX_ARGS=(
  --policy-dir "$POLICY_DIR"
  --onnx "$ONNX_PATH"
)
if [[ "$SKIP_VERIFY" -eq 1 ]]; then
  POLICY_TO_ONNX_ARGS+=(--skip-verify)
fi

ONNX_TO_RKNN_ARGS=(
  --onnx "$ONNX_PATH"
  --rknn "$RKNN_PATH"
  --target "$TARGET"
)
if [[ "$QUANTIZE" -eq 1 ]]; then
  ONNX_TO_RKNN_ARGS+=(--quantize)
fi
if [[ -n "$DATASET" ]]; then
  ONNX_TO_RKNN_ARGS+=(--dataset "$DATASET")
fi

echo "[1/2] DreamWaQ bundle -> fused ONNX"
"$PYTHON_BIN" "$POLICY_TO_ONNX" "${POLICY_TO_ONNX_ARGS[@]}"

echo "[2/2] ONNX -> RKNN"
"$PYTHON_BIN" "$ONNX_TO_RKNN" "${ONNX_TO_RKNN_ARGS[@]}"

echo
echo "Done"
echo "ONNX: $ONNX_PATH"
echo "RKNN: $RKNN_PATH"

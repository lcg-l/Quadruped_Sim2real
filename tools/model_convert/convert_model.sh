#!/usr/bin/env bash
set -euo pipefail

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"

POLICY1_PT_PATH="$ROOT_DIR/policy1.pt"
POLICY2_PT_PATH="$ROOT_DIR/policy2.pt"
POLICY1_ONNX_PATH="$ROOT_DIR/policy1.onnx"
POLICY2_ONNX_PATH="$ROOT_DIR/policy2.onnx"
POLICY1_RKNN_PATH="$ROOT_DIR/src/quadruped_deploy/policy/policy1.rknn"
POLICY2_RKNN_PATH="$ROOT_DIR/src/quadruped_deploy/policy/policy2.rknn"
NUM_SINGLE_OBS=45
FRAME_STACK=6
NUM_ACTIONS=12
TARGET="rk3588"
QUANTIZE=0
DATASET_PATH=""
SKIP_VERIFY=0

usage() {
  cat <<EOF
Usage: $(basename "$0") [options]

Options:
      --pt1 PATH              Policy 1 input .pt (default: $POLICY1_PT_PATH)
      --pt2 PATH              Policy 2 input .pt (default: $POLICY2_PT_PATH)
      --onnx1 PATH            Policy 1 output .onnx (default: $POLICY1_ONNX_PATH)
      --onnx2 PATH            Policy 2 output .onnx (default: $POLICY2_ONNX_PATH)
      --rknn1 PATH            Policy 1 output .rknn (default: $POLICY1_RKNN_PATH)
      --rknn2 PATH            Policy 2 output .rknn (default: $POLICY2_RKNN_PATH)
      --num-single-obs N      Single obs dim (default: $NUM_SINGLE_OBS)
      --frame-stack N         Frame stack count (default: $FRAME_STACK)
      --num-actions N         Expected action dim (default: $NUM_ACTIONS)
      --target NAME           RK target (default: $TARGET)
      --quantize              Enable RKNN quantization
      --dataset PATH          Calibration dataset list (required with --quantize)
      --skip-verify           Skip ONNX checker
  -h, --help                  Show this help

Policy 1 aliases: --pt/-p, --onnx/-o, --rknn/-r
EOF
}

require_value() {
  if [[ $# -lt 2 || -z "${2:-}" || "${2:-}" == -* ]]; then
    echo "Error: option $1 requires a value" >&2
    exit 2
  fi
}

while [[ $# -gt 0 ]]; do
  case "$1" in
    --pt1|-p|--pt)
      require_value "$@"
      POLICY1_PT_PATH="$2"
      shift 2
      ;;
    --pt2)
      require_value "$@"
      POLICY2_PT_PATH="$2"
      shift 2
      ;;
    --onnx1|-o|--onnx)
      require_value "$@"
      POLICY1_ONNX_PATH="$2"
      shift 2
      ;;
    --onnx2)
      require_value "$@"
      POLICY2_ONNX_PATH="$2"
      shift 2
      ;;
    --rknn1|-r|--rknn)
      require_value "$@"
      POLICY1_RKNN_PATH="$2"
      shift 2
      ;;
    --rknn2)
      require_value "$@"
      POLICY2_RKNN_PATH="$2"
      shift 2
      ;;
    --num-single-obs)
      require_value "$@"
      NUM_SINGLE_OBS="$2"
      shift 2
      ;;
    --frame-stack)
      require_value "$@"
      FRAME_STACK="$2"
      shift 2
      ;;
    --num-actions)
      require_value "$@"
      NUM_ACTIONS="$2"
      shift 2
      ;;
    --target)
      require_value "$@"
      TARGET="$2"
      shift 2
      ;;
    --quantize)
      QUANTIZE=1
      shift
      ;;
    --dataset)
      require_value "$@"
      DATASET_PATH="$2"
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

PT_TO_ONNX_SCRIPT="$ROOT_DIR/tools/model_convert/pt2onnx.py"
ONNX_TO_RKNN_SCRIPT="$ROOT_DIR/tools/model_convert/onnx2rknn.py"

if [[ ! -f "$PT_TO_ONNX_SCRIPT" || ! -f "$ONNX_TO_RKNN_SCRIPT" ]]; then
  echo "Error: converter scripts not found under tools/model_convert"
  exit 1
fi

for pt_path in "$POLICY1_PT_PATH" "$POLICY2_PT_PATH"; do
  if [[ ! -f "$pt_path" ]]; then
    echo "Error: PT model not found: $pt_path"
    exit 1
  fi
done

if [[ "$QUANTIZE" -eq 1 ]]; then
  if [[ -z "$DATASET_PATH" ]]; then
    echo "Error: --dataset is required with --quantize" >&2
    exit 2
  fi
  if [[ ! -f "$DATASET_PATH" ]]; then
    echo "Error: calibration dataset not found: $DATASET_PATH" >&2
    exit 1
  fi
fi

convert_policy() {
  local label="$1"
  local pt_path="$2"
  local onnx_path="$3"
  local rknn_path="$4"
  local pt_step="$5"
  local rknn_step="$6"

  mkdir -p "$(dirname "$onnx_path")"
  mkdir -p "$(dirname "$rknn_path")"

  local pt_to_onnx_args=(
    --pt "$pt_path"
    --onnx "$onnx_path"
    --num-single-obs "$NUM_SINGLE_OBS"
    --frame-stack "$FRAME_STACK"
    --num-actions "$NUM_ACTIONS"
  )
  if [[ "$SKIP_VERIFY" -eq 1 ]]; then
    pt_to_onnx_args+=(--skip-verify)
  fi

  local onnx_to_rknn_args=(
    --onnx "$onnx_path"
    --rknn "$rknn_path"
    --target "$TARGET"
    --num-single-obs "$NUM_SINGLE_OBS"
    --frame-stack "$FRAME_STACK"
  )
  if [[ "$QUANTIZE" -eq 1 ]]; then
    onnx_to_rknn_args+=(--quantize --dataset "$DATASET_PATH")
  fi

  echo "[$pt_step/4] $label: PT -> ONNX"
  "$PYTHON_BIN" "$PT_TO_ONNX_SCRIPT" "${pt_to_onnx_args[@]}"

  echo "[$rknn_step/4] $label: ONNX -> RKNN"
  "$PYTHON_BIN" "$ONNX_TO_RKNN_SCRIPT" "${onnx_to_rknn_args[@]}"
}

convert_policy "policy1" "$POLICY1_PT_PATH" "$POLICY1_ONNX_PATH" \
  "$POLICY1_RKNN_PATH" 1 2
convert_policy "policy2" "$POLICY2_PT_PATH" "$POLICY2_ONNX_PATH" \
  "$POLICY2_RKNN_PATH" 3 4

echo
echo "Done"
echo "policy1 ONNX: $POLICY1_ONNX_PATH"
echo "policy1 RKNN: $POLICY1_RKNN_PATH"
echo "policy2 ONNX: $POLICY2_ONNX_PATH"
echo "policy2 RKNN: $POLICY2_RKNN_PATH"

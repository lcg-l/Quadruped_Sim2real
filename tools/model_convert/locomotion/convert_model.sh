#!/usr/bin/env bash
# 验证选定机器人 locomotion profile 下的 policy.onnx，并转换为 RK3588 使用的模型。
set -Eeuo pipefail

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/../../.." && pwd)"
CONVERTER="$ROOT_DIR/tools/model_convert/locomotion/onnx2rknn.py"
POLICY_DIR="${POLICY_DIR:-$ROOT_DIR/robot/ri_4530/policy/locomotion}"

ONNX_PATH="$POLICY_DIR/policy.onnx"
RKNN_PATH="$POLICY_DIR/policy.rknn"
METADATA_PATH="$POLICY_DIR/metadata.yaml"
CONFIG_PATH="$POLICY_DIR/config.yaml"
TARGET="rk3588"
PYTHON_BIN="${PYTHON_BIN:-python3}"
FORWARD_ARGS=()

usage() {
  cat <<EOF
Usage: $(basename "$0") [options]

Converts the pinned HIM ONNX into a non-quantized RKNN and writes metadata
only after ONNX compatibility and RKNN Toolkit simulator parity pass.

  --onnx PATH          source ONNX (default: $ONNX_PATH)
  --compatible-onnx PATH
                       persisted compatibility ONNX (default: $POLICY_DIR/policy_compatible.onnx)
  --rknn PATH          RKNN output (default: $RKNN_PATH)
  --metadata PATH      generated metadata (default: $METADATA_PATH)
  --config PATH        reviewed policy profile (default: $CONFIG_PATH)
  --target NAME        rk3588 or rk3588s (default: $TARGET)
  --force              replace an existing RKNN atomically
  --validate-only      run ONNX/config/CPU checks only
  --dry-run            resolve and print planned work only
  --skip-checker       skip onnx.checker; ABI/CPU checks remain mandatory
  --allow-output-outside-policy
                       permit an explicit test output outside the default policy directory
  -h, --help           show this help
EOF
}

require_value() {
  if [[ $# -lt 2 || -z "${2:-}" || "${2:-}" == -* ]]; then
    echo "ERROR: option $1 requires a value" >&2
    exit 2
  fi
}

while [[ $# -gt 0 ]]; do
  case "$1" in
    --onnx)
      require_value "$@"; ONNX_PATH="$2"; shift 2 ;;
    --compatible-onnx)
      require_value "$@"; COMPATIBLE_ONNX_PATH="$2"; shift 2 ;;
    --rknn)
      require_value "$@"; RKNN_PATH="$2"; shift 2 ;;
    --metadata)
      require_value "$@"; METADATA_PATH="$2"; shift 2 ;;
    --config)
      require_value "$@"; CONFIG_PATH="$2"; shift 2 ;;
    --target)
      require_value "$@"; TARGET="$2"; shift 2 ;;
    --force|--validate-only|--dry-run|--skip-checker|--allow-output-outside-policy)
      FORWARD_ARGS+=("$1"); shift ;;
    -h|--help)
      usage; exit 0 ;;
    *)
      echo "ERROR: unknown option: $1" >&2
      usage >&2
      exit 2 ;;
  esac
done

case "${TARGET,,}" in
  rk3588|rk3588s) ;;
  *) echo "ERROR: target must be rk3588 or rk3588s" >&2; exit 2 ;;
esac

exec "$PYTHON_BIN" "$CONVERTER" \
  --onnx "$ONNX_PATH" \
  --compatible-onnx "${COMPATIBLE_ONNX_PATH:-$POLICY_DIR/policy_compatible.onnx}" \
  --rknn "$RKNN_PATH" \
  --metadata "$METADATA_PATH" \
  --config "$CONFIG_PATH" \
  --target "${TARGET,,}" \
  "${FORWARD_ARGS[@]}"

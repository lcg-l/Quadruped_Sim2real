#!/usr/bin/env bash
# Convert all installed RI-4530 ONNX policies to RKNN artifacts.
set -Eeuo pipefail

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd -P)"
ROOT_DIR="$(cd -- "$SCRIPT_DIR/../../.." && pwd -P)"
PYTHON_BIN="${PYTHON_BIN:-python3}"
source "$ROOT_DIR/tools/model_convert/rk3588_environment.sh"
sim2real_require_rk3588_conversion_environment "$ROOT_DIR" "$PYTHON_BIN"
exec "$PYTHON_BIN" "$SCRIPT_DIR/convert_all_policies.py" "$@"

#!/usr/bin/env bash
# Convert all installed RI-4530 ONNX policies to RKNN artifacts.
set -Eeuo pipefail

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd -P)"
exec "${PYTHON_BIN:-python3}" "$SCRIPT_DIR/convert_all_policies.py" "$@"

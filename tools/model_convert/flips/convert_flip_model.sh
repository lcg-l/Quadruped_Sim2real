#!/usr/bin/env bash
# Validate the RI-4438 Flip policy and convert its action-only graph to RKNN.
set -Eeuo pipefail

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/../../.." && pwd)"
PYTHON_BIN="${PYTHON_BIN:-python3}"

exec "$PYTHON_BIN" "$ROOT_DIR/tools/model_convert/flips/flip_onnx2rknn.py" "$@"


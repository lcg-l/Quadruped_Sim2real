#!/usr/bin/env bash
# Validate the RI-4438 Flip policy, convert its action-only graph to RKNN, and
# generate runtime reference CSVs for every available flip direction.
set -Eeuo pipefail

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd -P)"
ROOT_DIR="$(cd -- "$SCRIPT_DIR/../../.." && pwd -P)"
CONVERTER="$SCRIPT_DIR/flip_onnx2rknn.py"
NPZ_CONVERTER="$SCRIPT_DIR/npz_to_csv.py"
DEFAULT_POLICY_DIR="$ROOT_DIR/robot/ri_4530/policy/flips"
POLICY_DIR="${POLICY_DIR:-$DEFAULT_POLICY_DIR}"
PYTHON_BIN="${PYTHON_BIN:-python3}"
CSV_ONLY=0
FORWARD_ARGS=()

resolve_path() {
  local path="$1"
  if [[ "$path" = /* ]]; then
    printf '%s\n' "$path"
  else
    printf '%s/%s\n' "$ROOT_DIR" "$path"
  fi
}

require_value() {
  if [[ $# -lt 2 || -z "${2:-}" || "${2:-}" == -* ]]; then
    echo "ERROR: option $1 requires a value" >&2
    exit 2
  fi
}

usage() {
  cat <<EOF
Usage: $(basename "$0") [options]

Generates reference CSVs for backflip, frontflip, leftflip, and rightflip
when their ri4438_<direction>.npz files are present, then converts the
backflip model to an action-only ONNX and RKNN artifact.

  --policy-dir PATH  flip artifact directory (default: $DEFAULT_POLICY_DIR)
  --csv-only         generate reference CSVs without model conversion
  -h, --help         show this help

All other options are forwarded to flip_onnx2rknn.py.
EOF
}

while [[ $# -gt 0 ]]; do
  case "$1" in
    --policy-dir)
      require_value "$@"
      POLICY_DIR="$2"
      shift 2
      ;;
    --csv-only)
      CSV_ONLY=1
      shift
      ;;
    -h|--help)
      usage
      exit 0
      ;;
    *)
      FORWARD_ARGS+=("$1")
      shift
      ;;
  esac
done

POLICY_DIR="$(resolve_path "$POLICY_DIR")"

CSV_STATUS=0
DRY_RUN=0
for arg in "${FORWARD_ARGS[@]}"; do
  if [[ "$arg" == "--dry-run" ]]; then
    DRY_RUN=1
    break
  fi
done

for direction in backflip frontflip leftflip rightflip; do
  input_path="$POLICY_DIR/ri4438_${direction}.npz"
  output_path="$POLICY_DIR/${direction}_reference.csv"

  if [[ ! -f "$input_path" ]]; then
    echo "WARNING: missing reference NPZ, skipping CSV generation: $input_path" >&2
    continue
  fi

  if (( DRY_RUN )); then
    echo "DRY-RUN: would convert reference NPZ: $input_path -> $output_path"
    continue
  fi

  echo "Converting reference NPZ: $input_path -> $output_path"
  if ! "$PYTHON_BIN" "$NPZ_CONVERTER" \
    --input "$input_path" \
    --output "$output_path" \
    --force; then
    echo "WARNING: failed to generate reference CSV, skipping: $output_path" >&2
    CSV_STATUS=1
  fi
done

if (( CSV_ONLY )); then
  exit "$CSV_STATUS"
fi

MODEL_ARGS=(
  --onnx "$POLICY_DIR/backflip.onnx"
  --npz "$POLICY_DIR/ri4438_backflip.npz"
  --reference-csv "$POLICY_DIR/backflip_reference.csv"
  --action-only-onnx "$POLICY_DIR/flip_action.onnx"
  --rknn "$POLICY_DIR/flip.rknn"
  --metadata "$POLICY_DIR/metadata.yaml"
)

exec "$PYTHON_BIN" "$CONVERTER" "${MODEL_ARGS[@]}" "${FORWARD_ARGS[@]}"


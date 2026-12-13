#!/usr/bin/env bash
# Validate and convert every available RI-4438 Flip policy direction.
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
DIRECTIONS=(backflip frontflip leftflip rightflip)
SOURCE_MODEL_SUFFIX=".onnx"
SOURCE_REFERENCE_PREFIX="ri4438_"
SOURCE_REFERENCE_SUFFIX=".npz"
REFERENCE_CSV_SUFFIX="_reference.csv"
RKNN_SUFFIX=".rknn"
TEMP_DIR=""

cleanup() {
  if [[ -n "$TEMP_DIR" && -d "$TEMP_DIR" ]]; then
    rm -rf -- "$TEMP_DIR"
  fi
}
trap cleanup EXIT INT TERM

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

Generates reference CSVs and RKNN artifacts for backflip, frontflip, leftflip,
and rightflip when both their ONNX and NPZ source files are present.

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
TEMP_DIR="$(mktemp -d "${TMPDIR:-/tmp}/flip_convert.XXXXXX")"

CONVERSION_STATUS=0
DRY_RUN=0
for arg in "${FORWARD_ARGS[@]}"; do
  if [[ "$arg" == "--dry-run" ]]; then
    DRY_RUN=1
    break
  fi
done

for direction in "${DIRECTIONS[@]}"; do
  direction_name="${direction%flip}"
  onnx_path="$POLICY_DIR/${direction}${SOURCE_MODEL_SUFFIX}"
  input_path="$POLICY_DIR/${SOURCE_REFERENCE_PREFIX}${direction}${SOURCE_REFERENCE_SUFFIX}"
  output_path="$POLICY_DIR/${direction}${REFERENCE_CSV_SUFFIX}"
  action_path="$TEMP_DIR/${direction}_action.onnx"
  metadata_path="$TEMP_DIR/${direction}_metadata.yaml"
  if [[ -f "$POLICY_DIR/${direction}_action.onnx" ]]; then
    rm -- "$POLICY_DIR/${direction}_action.onnx"
  fi

  if [[ ! -f "$input_path" ]]; then
    echo "WARNING: missing reference NPZ, skipping direction: $input_path" >&2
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
    CONVERSION_STATUS=1
    continue
  fi

  if [[ ! -f "$onnx_path" ]]; then
    echo "WARNING: missing source ONNX, skipping model conversion: $onnx_path" >&2
    continue
  fi

  if (( DRY_RUN )); then
    echo "DRY-RUN: would convert model: $onnx_path -> $POLICY_DIR/${direction}${RKNN_SUFFIX}"
    continue
  fi

  echo "Converting flip model: $direction_name"
  if ! "$PYTHON_BIN" "$CONVERTER" \
    --direction "$direction_name" \
    --onnx "$onnx_path" \
    --npz "$input_path" \
    --reference-csv "$output_path" \
    --action-only-onnx "$action_path" \
    --rknn "$POLICY_DIR/${direction}${RKNN_SUFFIX}" \
    --metadata "$metadata_path" \
    "${FORWARD_ARGS[@]}"; then
    echo "WARNING: failed to convert flip model, skipping direction: $direction_name" >&2
    CONVERSION_STATUS=1
  fi
done

if (( CSV_ONLY )); then
  exit "$CONVERSION_STATUS"
fi
exit "$CONVERSION_STATUS"


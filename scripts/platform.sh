#!/usr/bin/env bash
# Shared target-platform detection for build and deployment entrypoints.

sim2real_platform() {
  local override="${SIM2REAL_PLATFORM:-}"
  local identity=''
  if [[ -n "$override" && "${override,,}" != auto ]]; then
    printf '%s\n' "${override,,}"
    return 0
  fi
  if [[ -r /proc/device-tree/model ]]; then
    identity+="$(tr -d '\0' </proc/device-tree/model 2>/dev/null || true) "
  fi
  if [[ -r /proc/device-tree/compatible ]]; then
    identity+="$(tr '\0' ' ' </proc/device-tree/compatible 2>/dev/null || true) "
  fi
  identity+="$(uname -r 2>/dev/null || true)"
  identity="${identity,,}"
  case "$identity" in
    *rk3588*|*rockchip*) printf '%s\n' rk3588 ;;
    *orin*|*tegra234*|*tegra-234*) printf '%s\n' orin ;;
    *) printf '%s\n' generic ;;
  esac
}

sim2real_policy_backend() {
  case "$(sim2real_platform)" in
    rk3588) printf '%s\n' npu ;;
    orin) printf '%s\n' cpu ;;
    *) printf '%s\n' unknown ;;
  esac
}

sim2real_vision_policy_backend() {
  case "$(sim2real_platform)" in
    rk3588) printf '%s\n' npu ;;
    orin) printf '%s\n' gpu ;;
    *) printf '%s\n' unknown ;;
  esac
}

sim2real_version_at_least() {
  local actual="$1"
  local required="$2"
  [[ "$(printf '%s\n%s\n' "$required" "$actual" | sort -V | head -n 1)" == "$required" ]]
}

sim2real_validate_orin_onnxruntime() {
  local runtime_root="$1"
  local minimum_version="${2:-1.31.1}"
  local version_file="$runtime_root/VERSION_NUMBER"
  local runtime_version=''
  local dependency_errors=''

  if [[ ! -f "$version_file" ]]; then
    version_file="$runtime_root/share/onnx_runtime/VERSION_NUMBER"
    if [[ ! -f "$version_file" ]]; then
      echo "ERROR: ONNX Runtime root lacks VERSION_NUMBER: $runtime_root" >&2
      return 1
    fi
  fi
  runtime_version="$(tr -d '[:space:]' <"$version_file")"
  if [[ -z "$runtime_version" ]] ||
     ! sim2real_version_at_least "$runtime_version" "$minimum_version"; then
    echo "ERROR: ONNX Runtime $minimum_version or newer is required on Orin; found ${runtime_version:-unknown} in $runtime_root." >&2
    echo "The older ARM64 runtime can corrupt memory during the first policy inference." >&2
    return 1
  fi
  if [[ "$runtime_version" != "1.31.1" ]]; then
    echo "ERROR: this workspace currently validates the Orin ONNX Runtime 1.31.1 bundle; found $runtime_version." >&2
    echo "Update the pinned build script and validation record before changing runtime versions." >&2
    return 1
  fi

  local required_path=''
  for required_path in \
      "$runtime_root/include/onnxruntime_c_api.h" \
      "$runtime_root/lib/libonnxruntime.so" \
      "$runtime_root/lib/libonnxruntime_providers_shared.so" \
      "$runtime_root/lib/libonnxruntime_providers_cuda.so"; do
    if [[ ! -e "$required_path" ]]; then
      echo "ERROR: incomplete Orin ONNX Runtime bundle; missing $required_path" >&2
      return 1
    fi
  done

  if command -v strings >/dev/null 2>&1 &&
     ! strings "$runtime_root/lib/libonnxruntime.so" |
       grep -Fx "VERS_$runtime_version" >/dev/null; then
    echo "ERROR: VERSION_NUMBER says $runtime_version, but libonnxruntime.so reports a different binary version." >&2
    return 1
  fi

  if command -v ldd >/dev/null 2>&1; then
    dependency_errors="$(ldd "$runtime_root/lib/libonnxruntime_providers_cuda.so" 2>&1 |
      grep 'not found' || true)"
    if [[ -n "$dependency_errors" ]]; then
      echo "ERROR: ONNX Runtime CUDA provider has unresolved dependencies:" >&2
      printf '%s\n' "$dependency_errors" >&2
      return 1
    fi
  fi
}

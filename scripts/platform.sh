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

#!/usr/bin/env bash
# Ubuntu 22.04 / ROS 2 Humble workspace build.
set -Eeuo pipefail
ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
DRY_RUN=0
BUILD_TYPE=Release
TARGET_PLATFORM="${SIM2REAL_PLATFORM:-auto}"
declare -a EXTRA_CMAKE_ARGS=()
while [[ $# -gt 0 ]]; do
  case "$1" in
    --dry-run) DRY_RUN=1; shift ;;
    --build-type|--cmake-arg|--platform)
      if [[ $# -lt 2 || -z "$2" ]]; then echo "ERROR: $1 requires a value" >&2; exit 2; fi
      if [[ "$1" == --build-type ]]; then
        BUILD_TYPE="$2"
      elif [[ "$1" == --platform ]]; then
        TARGET_PLATFORM="${2,,}"
      else
        EXTRA_CMAKE_ARGS+=("$2")
      fi
      shift 2 ;;
    -h|--help)
      echo "Usage: $0 [--dry-run] [--build-type Release|Debug] [--platform auto|rk3588|orin|generic] [--cmake-arg ARG]"
      echo "Requires ROS 2 Humble and colcon; outputs: build/, install/, log/."
      exit 0 ;;
    *) echo "ERROR: unknown option: $1" >&2; exit 2 ;;
  esac
done
source "$ROOT_DIR/scripts/platform.sh"
if [[ "$TARGET_PLATFORM" == auto ]]; then
  TARGET_PLATFORM="$(sim2real_platform)"
fi
case "$TARGET_PLATFORM" in
  rk3588)
    EXTRA_CMAKE_ARGS+=(
      -DQUADRUPED_POLICY_USE_RKNN=ON
      -DQUADRUPED_POLICY_USE_ONNXRUNTIME=OFF
      -DQUADRUPED_POLICY_USE_ONNXRUNTIME_CUDA=OFF
      -DQUADRUPED_FLIP_POLICY_USE_RKNN=ON
      -DQUADRUPED_FLIP_POLICY_USE_ONNXRUNTIME=OFF)
    ;;
  orin)
    EXTRA_CMAKE_ARGS+=(
      -DQUADRUPED_POLICY_USE_RKNN=OFF
      -DQUADRUPED_POLICY_USE_ONNXRUNTIME=ON
      -DQUADRUPED_POLICY_USE_ONNXRUNTIME_CUDA=ON
      -DONNX_RUNTIME_REQUIRE_CUDA=ON
      -DQUADRUPED_FLIP_POLICY_USE_RKNN=OFF
      -DQUADRUPED_FLIP_POLICY_USE_ONNXRUNTIME=ON)
    orin_onnxruntime_root="${SIM2REAL_ONNXRUNTIME_ROOT:-/opt/onnxruntime-gpu}"
    sim2real_validate_orin_onnxruntime "$orin_onnxruntime_root" 1.31.1
    EXTRA_CMAKE_ARGS+=("-DONNX_RUNTIME_ROOT=$orin_onnxruntime_root")
    ;;
  generic)
    EXTRA_CMAKE_ARGS+=(
      -DQUADRUPED_POLICY_USE_RKNN=OFF
      -DQUADRUPED_POLICY_USE_ONNXRUNTIME=OFF
      -DQUADRUPED_POLICY_USE_ONNXRUNTIME_CUDA=OFF
      -DQUADRUPED_FLIP_POLICY_USE_RKNN=OFF
      -DQUADRUPED_FLIP_POLICY_USE_ONNXRUNTIME=OFF)
    ;;
  *) echo "ERROR: unsupported platform: $TARGET_PLATFORM" >&2; exit 2 ;;
esac
build_command=(colcon build --executor sequential --cmake-args
  "-DCMAKE_BUILD_TYPE=$BUILD_TYPE" "${EXTRA_CMAKE_ARGS[@]}")
if (( DRY_RUN )); then
  printf 'cd %q\n' "$ROOT_DIR"
  printf 'source /opt/ros/humble/setup.bash\n'
  printf '%q ' "${build_command[@]}"; printf '\n'
  exit 0
fi
if [[ ! -f /opt/ros/humble/setup.bash ]]; then
  echo 'ERROR: install ROS 2 Humble on Ubuntu 22.04 first (see README.md).' >&2; exit 1
fi
if [[ -n "${ROS_DISTRO:-}" && "$ROS_DISTRO" != humble ]]; then
  echo 'ERROR: another ROS distribution is sourced; open a clean terminal.' >&2; exit 1
fi
set +u
source /opt/ros/humble/setup.bash
set -u
command -v colcon >/dev/null || { echo 'ERROR: install python3-colcon-common-extensions.' >&2; exit 1; }
export CMAKE_BUILD_PARALLEL_LEVEL="${CMAKE_BUILD_PARALLEL_LEVEL:-4}"
export MAKEFLAGS="${MAKEFLAGS:--j4}"
cd "$ROOT_DIR"
"${build_command[@]}"
printf 'Build OK. Run: source %q/install/setup.bash\n' "$ROOT_DIR"

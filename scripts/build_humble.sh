#!/usr/bin/env bash
# Ubuntu 22.04 / ROS 2 Humble workspace build.
set -Eeuo pipefail
ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
DRY_RUN=0
RUN_TESTS=0
BUILD_TYPE=Release
declare -a EXTRA_CMAKE_ARGS=()
while [[ $# -gt 0 ]]; do
  case "$1" in
    --dry-run) DRY_RUN=1; shift ;;
    --test) RUN_TESTS=1; shift ;;
    --build-type|--cmake-arg)
      if [[ $# -lt 2 || -z "$2" ]]; then echo "ERROR: $1 requires a value" >&2; exit 2; fi
      if [[ "$1" == --build-type ]]; then BUILD_TYPE="$2"; else EXTRA_CMAKE_ARGS+=("$2"); fi
      shift 2 ;;
    -h|--help)
      echo "Usage: $0 [--dry-run] [--test] [--build-type Release|Debug] [--cmake-arg ARG]"
      echo "Requires ROS 2 Humble and colcon; outputs: build/, install/, log/."
      exit 0 ;;
    *) echo "ERROR: unknown option: $1" >&2; exit 2 ;;
  esac
done
build_command=(colcon build --executor sequential --cmake-args
  "-DCMAKE_BUILD_TYPE=$BUILD_TYPE" "${EXTRA_CMAKE_ARGS[@]}")
if (( DRY_RUN )); then
  printf 'cd %q\n' "$ROOT_DIR"
  printf 'source /opt/ros/humble/setup.bash\n'
  printf '%q ' "${build_command[@]}"; printf '\n'
  if (( RUN_TESTS )); then printf 'colcon test --return-code-on-test-failure\ncolcon test-result --verbose\n'; fi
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
if (( RUN_TESTS )); then
  colcon test --executor sequential --return-code-on-test-failure
  colcon test-result --verbose
fi
printf 'Build OK. Run: source %q/install/setup.bash\n' "$ROOT_DIR"

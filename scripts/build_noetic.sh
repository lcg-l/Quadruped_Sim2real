#!/usr/bin/env bash
# 使用主机安装的 ROS1 Noetic 编译此工作区。
set -Eeuo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ROOT_DIR="$(cd "$SCRIPT_DIR/.." && pwd)"
DRY_RUN=0
BUILD_TYPE="Release"
declare -a EXTRA_CMAKE_ARGS=()

usage() {
  cat <<EOF
Usage: $(basename "$0") [options]

Build this workspace with native ROS1 Noetic and catkin tools.

Options:
      --dry-run           Print commands without building
      --build-type TYPE   CMake build type (default: Release)
      --cmake-arg ARG     Extra CMake argument; may be repeated
  -h, --help              Show this help

Requires /opt/ros/noetic/setup.bash and python3-catkin-tools.
Build outputs are written to this workspace's build/devel directories.
EOF
}

while [[ $# -gt 0 ]]; do
  case "$1" in
    --dry-run) DRY_RUN=1; shift ;;
    --build-type)
      if [[ $# -lt 2 || -z "$2" || "$2" == -* ]]; then
        echo "ERROR: --build-type requires a value" >&2
        exit 2
      fi
      BUILD_TYPE="$2"; shift 2
      ;;
    --cmake-arg)
      if [[ $# -lt 2 || -z "$2" ]]; then
        echo "ERROR: --cmake-arg requires a value" >&2
        exit 2
      fi
      EXTRA_CMAKE_ARGS+=("$2"); shift 2
      ;;
    -h|--help) usage; exit 0 ;;
    *) echo "ERROR: unknown option: $1" >&2; usage >&2; exit 2 ;;
  esac
done

build_command=(catkin build --no-status --summarize --cmake-args
  "-DCMAKE_BUILD_TYPE=$BUILD_TYPE" "${EXTRA_CMAKE_ARGS[@]}")

if [[ "$DRY_RUN" -eq 1 ]]; then
  printf 'cd %q\n' "$ROOT_DIR"
  printf 'source /opt/ros/noetic/setup.bash\n'
  printf '%q ' "${build_command[@]}"
  printf '\n'
  exit 0
fi

if [[ ! -f /opt/ros/noetic/setup.bash ]]; then
  echo "ERROR: /opt/ros/noetic/setup.bash is missing; install ROS1 Noetic before building." >&2
  exit 1
fi
# Noetic 环境钩子可能读取尚未设置的变量。
set +u
# shellcheck disable=SC1091
source /opt/ros/noetic/setup.bash
set -u
if ! command -v catkin >/dev/null 2>&1; then
  echo "ERROR: catkin is missing; install python3-catkin-tools before building." >&2
  exit 1
fi

cd "$ROOT_DIR"
"${build_command[@]}"
echo "Build OK. Run: source $ROOT_DIR/devel/setup.bash"

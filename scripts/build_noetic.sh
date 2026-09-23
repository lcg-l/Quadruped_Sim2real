#!/usr/bin/env bash
# Build Sim2real_master with ROS1 Noetic on Ubuntu 22.04 or Ubuntu 20.04.
#
# Default mode builds the local Ubuntu 20.04/ROS1 image (if needed), then
# mounts this workspace and runs catkin build in the container. --native is
# provided for the Ubuntu 20.04 robot, where /opt/ros/noetic is installed
# natively. --dry-run never contacts Docker and prints the exact commands.
set -Eeuo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ROOT_DIR="$(cd "$SCRIPT_DIR/.." && pwd)"
DOCKERFILE="$ROOT_DIR/docker/Dockerfile.noetic"
IMAGE_NAME="${NOETIC_IMAGE:-sim2real-master:noetic}"
PLATFORM="${NOETIC_PLATFORM:-}"
MODE="container"
BUILD_IMAGE=1
DRY_RUN=0
BUILD_TYPE="Release"
declare -a EXTRA_CMAKE_ARGS=()

usage() {
  cat <<EOF
Usage: $(basename "$0") [options]

Build this ROS1 catkin workspace with Ubuntu 20.04 + ROS1 Noetic.

Modes:
      --native              Use the host's /opt/ros/noetic (robot target)
      --no-image-build      Reuse an existing Docker image
      --dry-run              Print commands; do not contact Docker or build

Options:
      --image NAME          Docker image name (default: $IMAGE_NAME)
      --platform PLATFORM   Docker platform, e.g. linux/amd64 or linux/arm64
      --build-type TYPE     CMake build type (default: $BUILD_TYPE)
      --cmake-arg ARG       Extra CMake argument; may be repeated
  -h, --help                Show this help

Container outputs are mounted into the workspace's ignored build/devel
directories. The Dockerfile never copies or overwrites source files.
Use --platform linux/arm64 only when Docker/binfmt can execute ARM64 images;
the x86 host cannot run the ARM64 RKNN runtime natively.
EOF
}

require_value() {
  if [[ $# -lt 2 || -z "${2:-}" || "${2:-}" == -* ]]; then
    echo "ERROR: option $1 requires a value" >&2
    exit 2
  fi
}

while [[ $# -gt 0 ]]; do
  case "$1" in
    --native)
      MODE="native"
      shift
      ;;
    --no-image-build|--run-only)
      BUILD_IMAGE=0
      shift
      ;;
    --dry-run)
      DRY_RUN=1
      shift
      ;;
    --image)
      require_value "$@"
      IMAGE_NAME="$2"
      shift 2
      ;;
    --platform)
      require_value "$@"
      PLATFORM="$2"
      shift 2
      ;;
    --build-type)
      require_value "$@"
      BUILD_TYPE="$2"
      shift 2
      ;;
    --cmake-arg)
      if [[ $# -lt 2 || -z "${2:-}" ]]; then
        echo "ERROR: option $1 requires a value" >&2
        exit 2
      fi
      EXTRA_CMAKE_ARGS+=("$2")
      shift 2
      ;;
    -h|--help)
      usage
      exit 0
      ;;
    *)
      echo "ERROR: unknown option: $1" >&2
      usage >&2
      exit 2
      ;;
  esac
done

if [[ ! -f "$DOCKERFILE" ]]; then
  echo "ERROR: Noetic Dockerfile not found: $DOCKERFILE" >&2
  exit 1
fi

printf -v quoted_build_type '%q' "$BUILD_TYPE"
container_command="set -Eeuo pipefail; source /opt/ros/noetic/setup.bash; command -v catkin >/dev/null || { echo 'ERROR: catkin is missing inside Noetic image' >&2; exit 1; }; catkin build --no-status --summarize --cmake-args -DCMAKE_BUILD_TYPE=$quoted_build_type"
for arg in "${EXTRA_CMAKE_ARGS[@]}"; do
  # Pass each user argument as one shell-quoted token into the container.
  printf -v quoted_arg '%q' "$arg"
  container_command+=" $quoted_arg"
done

if [[ "$DRY_RUN" -eq 1 ]]; then
  if [[ "$MODE" == "native" ]]; then
    printf 'DRY-RUN: source /opt/ros/noetic/setup.bash && '
    printf 'catkin build --no-status --summarize --cmake-args -DCMAKE_BUILD_TYPE=%q ' "$BUILD_TYPE"
    printf '%q ' "${EXTRA_CMAKE_ARGS[@]}"
    printf '\n'
  else
    build_command=(docker build --file "$DOCKERFILE" --tag "$IMAGE_NAME")
    if [[ -n "$PLATFORM" ]]; then
      build_command+=(--platform "$PLATFORM")
    fi
    # The Dockerfile has no COPY instructions; use its directory as context so
    # Docker does not upload the whole workspace or its model files.
    build_command+=("$ROOT_DIR/docker")
    run_command=(docker run --rm --init --user "$(id -u):$(id -g)" --env HOME=/tmp/catkin-home)
    if [[ -n "$PLATFORM" ]]; then
      run_command+=(--platform "$PLATFORM")
    fi
    run_command+=(--volume "$ROOT_DIR:/workspace" --workdir /workspace "$IMAGE_NAME" bash -lc "$container_command")
    printf 'DRY-RUN: '
    printf '%q ' "${build_command[@]}"
    printf '\n'
    if [[ "$BUILD_IMAGE" -eq 0 ]]; then
      echo "DRY-RUN: image build skipped (--no-image-build)"
    fi
    printf 'DRY-RUN: '
    printf '%q ' "${run_command[@]}"
    printf '\n'
  fi
  echo "DRY-RUN: no Docker daemon, host source, or build artifact was touched"
  exit 0
fi

run_catkin() {
  if [[ ! -f /opt/ros/noetic/setup.bash ]]; then
    echo "ERROR: /opt/ros/noetic/setup.bash is missing; install ROS1 Noetic or use container mode" >&2
    return 1
  fi
  if ! command -v catkin >/dev/null 2>&1; then
    echo "ERROR: catkin command is missing; install python3-catkin-tools" >&2
    return 1
  fi
  # shellcheck disable=SC1091
  source /opt/ros/noetic/setup.bash
  catkin build --no-status --summarize \
    --cmake-args "-DCMAKE_BUILD_TYPE=$BUILD_TYPE" "${EXTRA_CMAKE_ARGS[@]}"
}

if [[ "$MODE" == "native" ]]; then
  echo "Building natively with ROS1 Noetic"
  run_catkin
  exit $?
fi

if ! command -v docker >/dev/null 2>&1; then
  echo "ERROR: Docker CLI is not installed. On Ubuntu 22.04 install Docker, or run this script on the Ubuntu 20.04 robot with --native." >&2
  exit 3
fi
if ! docker info >/dev/null 2>&1; then
  echo "ERROR: Docker daemon is unavailable or permission was denied." >&2
  echo "       Check that the daemon is running and that '$USER' can access /var/run/docker.sock." >&2
  echo "       Use --dry-run to inspect commands, or use --native on Ubuntu 20.04 + ROS1 Noetic." >&2
  exit 3
fi

if [[ "$BUILD_IMAGE" -eq 1 ]]; then
  build_command=(docker build --file "$DOCKERFILE" --tag "$IMAGE_NAME")
  if [[ -n "$PLATFORM" ]]; then
    build_command+=(--platform "$PLATFORM")
  fi
  # The Dockerfile has no COPY instructions; use its directory as context so
  # Docker does not upload the whole workspace or its model files.
  build_command+=("$ROOT_DIR/docker")
  echo "Building Noetic image: $IMAGE_NAME"
  "${build_command[@]}"
else
  if ! docker image inspect "$IMAGE_NAME" >/dev/null 2>&1; then
    echo "ERROR: Docker image '$IMAGE_NAME' is not available and image build was disabled." >&2
    echo "       Remove --no-image-build or build it with: docker build -f '$DOCKERFILE' -t '$IMAGE_NAME' '$ROOT_DIR/docker'" >&2
    exit 3
  fi
fi

run_command=(
  docker run --rm --init
  --user "$(id -u):$(id -g)"
  --env HOME=/tmp/catkin-home
  --volume "$ROOT_DIR:/workspace"
  --workdir /workspace
)
if [[ -n "$PLATFORM" ]]; then
  run_command+=(--platform "$PLATFORM")
fi
run_command+=("$IMAGE_NAME" bash -lc "$container_command")

echo "Building workspace in Ubuntu 20.04 + ROS1 Noetic container"
"${run_command[@]}"
echo "Build OK. Container-generated build/devel artifacts are under the ignored workspace directories."

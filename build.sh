#!/usr/bin/env bash
# 一键编译原生 ROS1 Noetic 工作区。
set -Eeuo pipefail

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
exec "$ROOT_DIR/scripts/build_noetic.sh" "$@"

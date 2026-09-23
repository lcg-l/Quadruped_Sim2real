#!/usr/bin/env bash
# 一键编译 Quadruped_Sim2real 工作区。
#
# Ubuntu 20.04 实机优先使用原生 ROS1 Noetic；Ubuntu 22.04 开发机没有
# Noetic 时自动交给 Ubuntu 20.04 + ROS1 Noetic 容器。传入 --native/--dry-run
# 等参数时直接转发给容器构建脚本。
set -Eeuo pipefail

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

if [[ "$#" -eq 0 ]] && [[ -f /opt/ros/noetic/setup.bash ]] && command -v catkin >/dev/null 2>&1; then
  cd "$ROOT_DIR"
  # shellcheck disable=SC1091
  source /opt/ros/noetic/setup.bash
  catkin build --no-status --summarize --cmake-args -DCMAKE_BUILD_TYPE=Release
  echo
  echo "Build OK. Run: source devel/setup.bash"
else
  exec "$ROOT_DIR/scripts/build_noetic.sh" "$@"
fi

#!/usr/bin/env bash
# 一键编译 Quadruped_Sim2real 工作区
set -e
cd "$(dirname "$0")"
source /opt/ros/noetic/setup.bash
catkin build -DCMAKE_BUILD_TYPE=Release
echo
echo "Build OK. Run:  source devel/setup.bash"

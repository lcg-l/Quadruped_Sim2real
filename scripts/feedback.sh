#!/usr/bin/env bash
# 调零后查看 12 电机的实际位置/速度/力矩
set -e
cd "$(dirname "$0")/.."
source devel/setup.bash
roslaunch quadruped_deploy feedback_htdw_4438.launch

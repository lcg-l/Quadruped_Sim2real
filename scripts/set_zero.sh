#!/usr/bin/env bash
# 调零: 把当前物理姿态写入电气零位.
# 使用前必须将机器人摆好 motor_zero_angles 对应姿态:
#   12 个关节 URDF 角度 == [0, 0.9, -1.5] x4
set -e
cd "$(dirname "$0")/.."
source devel/setup.bash
roslaunch quadruped_deploy set_zero_htdw_4438.launch

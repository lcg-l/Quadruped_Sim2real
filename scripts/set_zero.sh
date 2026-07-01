#!/usr/bin/env bash
# 调零: 把当前物理姿态写入电气零位.
# 使用前必须将机器人摆好 motor_zero_angles 对应姿态:
#   12 个关节 URDF 角度 == [0, 0.9, -1.5] x4
# 默认同时调零 12 个电机；传入 0..11 只调零对应 Motors[] 索引。
set -e
if [ "$#" -gt 1 ]; then
  echo "Usage: $0 [motor_index|-1]" >&2
  exit 1
fi
MOTOR_INDEX="${1:--1}"
cd "$(dirname "$0")/.."
source devel/setup.bash
roslaunch quadruped_deploy set_zero_htdw_4438.launch motor_index:="$MOTOR_INDEX"

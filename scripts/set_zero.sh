#!/usr/bin/env bash
# 调零: 把当前物理姿态写入电气零位.
# 使用前必须将机器人摆好 motor_zero_angles 对应姿态:
#   [0.5807, 0.9206, -2.5307], [-0.5807, 0.9206, -2.5307] 重复两次
# 默认同时调零 12 个电机；传入 0..11 只调零对应 Motors[] 索引。
set -Eeuo pipefail
if [ "$#" -gt 1 ]; then
  echo "Usage: $0 [motor_index|-1]" >&2
  exit 1
fi
MOTOR_INDEX="${1:--1}"
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "$SCRIPT_DIR/.." && pwd)"
POLICY_ROOT="${SIM2REAL_POLICY_ROOT:-$REPO_ROOT/policy}"
POLICY_NAME="${SIM2REAL_POLICY_NAME:-himloco}"

cd "$REPO_ROOT"
set +u
source "$REPO_ROOT/devel/setup.bash"
set -u
roslaunch quadruped_deploy set_zero_htdw_4438.launch \
  policy_root:="$POLICY_ROOT" policy_name:="$POLICY_NAME" \
  motor_index:="$MOTOR_INDEX"

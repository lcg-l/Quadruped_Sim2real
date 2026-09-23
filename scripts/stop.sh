#!/usr/bin/env bash
# 一键停止 HTDW-4438 部署相关进程
set -uo pipefail
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "$SCRIPT_DIR/.." && pwd)"
cd "$REPO_ROOT"

source "$REPO_ROOT/devel/setup.bash" >/dev/null 2>&1 || true

ROS_NODES=(
  "/quadruped_deploy_node"
  "/yesense_imu_node"
  "/joy_node"
  "/joy_teleop"
)

PROCESS_PATTERNS=(
  "roslaunch quadruped_deploy deploy_htdw_4438.launch"
  "quadruped_deploy_node"
  "yesense_imu_node"
  "joy_node"
  "joy_teleop.py"
)

echo "[stop] 停止 quadruped deploy 相关进程..."

ROS_GRACE_SECONDS="${STOP_ROS_GRACE_SECONDS:-5}"
TERM_GRACE_SECONDS="${STOP_TERM_GRACE_SECONDS:-5}"
if ! [[ "$ROS_GRACE_SECONDS" =~ ^[1-9][0-9]*$ ]] ||
   ! [[ "$TERM_GRACE_SECONDS" =~ ^[1-9][0-9]*$ ]]; then
  echo "[stop] ERROR: STOP_ROS_GRACE_SECONDS 和 STOP_TERM_GRACE_SECONDS 必须是正整数" >&2
  exit 2
fi

matching_pids() {
  local pattern="$1"
  pgrep -f -- "$pattern" 2>/dev/null || true
}

any_processes_running() {
  local pattern
  for pattern in "${PROCESS_PATTERNS[@]}"; do
    if [[ -n "$(matching_pids "$pattern")" ]]; then
      return 0
    fi
  done
  return 1
}

wait_for_exit() {
  local timeout_seconds="$1"
  local deadline=$((SECONDS + timeout_seconds))
  while any_processes_running; do
    if (( SECONDS >= deadline )); then
      return 1
    fi
    sleep 0.2
  done
  return 0
}

# 优先通过 ROS API 优雅结束节点
if command -v rosnode >/dev/null 2>&1 && rosnode list >/dev/null 2>&1; then
  for node in "${ROS_NODES[@]}"; do
    if rosnode list 2>/dev/null | grep -qx "$node"; then
      echo "[stop] rosnode kill $node"
      timeout 2s rosnode kill "$node" >/dev/null 2>&1 || true
    fi
  done
fi

# 给节点析构函数留出发送 MODE_STOP 和排空串口的时间。
if ! wait_for_exit "$ROS_GRACE_SECONDS"; then
  for pattern in "${PROCESS_PATTERNS[@]}"; do
    if [[ -n "$(matching_pids "$pattern")" ]]; then
      echo "[stop] TERM: $pattern"
      pkill -15 -f -- "$pattern" >/dev/null 2>&1 || true
    fi
  done
fi

# TERM 后仍不退出时保持故障可见。这里绝不发送 SIGKILL，因为 SIGKILL 会
# 绕过节点的停止帧、串口排空和析构清理。
wait_for_exit "$TERM_GRACE_SECONDS" || true

REMAINING="$(pgrep -af -- 'deploy_htdw_4438.launch|quadruped_deploy_node|yesense_imu_node|joy_node|joy_teleop.py' || true)"

if [[ -n "$REMAINING" ]]; then
  echo "[stop] ERROR: 安全退出超时；未使用 SIGKILL，电机停止状态无法确认。" >&2
  echo "[stop] 仍有残留进程:" >&2
  echo "$REMAINING" >&2
  exit 1
fi

echo "[stop] 进程已安全退出；当前电机协议无 MODE_STOP ACK，硬件失能状态未确认" >&2

#!/usr/bin/env bash
# 一键停止 DreamWaQ ri_4438 部署相关进程
set -u
cd "$(dirname "$0")/.."

source devel/setup.bash >/dev/null 2>&1 || true

ROS_NODES=(
  "/quadruped_deploy_node"
  "/yesense_imu_node"
  "/joy_node"
  "/joy_teleop"
)

PROCESS_PATTERNS=(
  "roslaunch quadruped_deploy deploy_ri_4438.launch"
  "quadruped_deploy_node"
  "yesense_imu_node"
  "joy_node"
  "joy_teleop.py"
)

echo "[stop] 停止 quadruped deploy 相关进程..."

# 优先通过 ROS API 优雅结束节点
if command -v rosnode >/dev/null 2>&1 && rosnode list >/dev/null 2>&1; then
  for node in "${ROS_NODES[@]}"; do
    if rosnode list 2>/dev/null | grep -qx "$node"; then
      echo "[stop] rosnode kill $node"
      rosnode kill "$node" >/dev/null 2>&1 || true
    fi
  done
fi

# 再对进程发送 TERM 信号
for pattern in "${PROCESS_PATTERNS[@]}"; do
  if pgrep -af -- "$pattern" >/dev/null 2>&1; then
    echo "[stop] TERM: $pattern"
    pkill -15 -f -- "$pattern" >/dev/null 2>&1 || true
  fi
done

# 仍未退出时强制结束
for pattern in "${PROCESS_PATTERNS[@]}"; do
  if pgrep -af -- "$pattern" >/dev/null 2>&1; then
    echo "[stop] KILL: $pattern"
    pkill -9 -f -- "$pattern" >/dev/null 2>&1 || true
  fi
done

REMAINING="$(pgrep -af -- 'deploy_ri_4438.launch|quadruped_deploy_node|yesense_imu_node|joy_node|joy_teleop.py' || true)"

if [[ -n "$REMAINING" ]]; then
  echo "[stop] 仍有残留进程:"
  echo "$REMAINING"
  exit 1
fi

echo "[stop] 已停止完成"

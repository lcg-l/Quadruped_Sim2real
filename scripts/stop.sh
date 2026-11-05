#!/usr/bin/env bash
# SIGINT to the launch parent lets the controller send MODE_STOP and join its threads.
set -Eeuo pipefail
REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
PID_FILE="$REPO_ROOT/.runtime/deploy.pid"
if [[ ! -f "$PID_FILE" ]]; then
  echo '[stop] No deployment started by scripts/deploy.sh; use Ctrl-C in a direct ros2 launch terminal.'
  exit 0
fi
read -r deploy_pid < "$PID_FILE"
if [[ ! "$deploy_pid" =~ ^[1-9][0-9]*$ ]]; then echo 'ERROR: invalid deployment PID file.' >&2; exit 1; fi
if [[ ! -r "/proc/$deploy_pid/cmdline" ]]; then rm -f "$PID_FILE"; echo '[stop] Deployment already exited.'; exit 0; fi
command_line="$(tr '\0' ' ' < "/proc/$deploy_pid/cmdline")"
if [[ "$command_line" != *'ros2 launch quadruped_deploy deploy.launch.py'* &&
      "$command_line" != *'ros2 launch quadruped_deploy deploy_ri_4530.launch.py'* &&
      "$command_line" != *'ros2 launch quadruped_deploy deploy_ri_4438.launch.py'* ]]; then
  echo 'ERROR: PID no longer belongs to the deployment; refusing to signal it.' >&2; exit 1
fi
timeout_seconds="${STOP_ROS_GRACE_SECONDS:-15}"
if [[ ! "$timeout_seconds" =~ ^[1-9][0-9]*$ ]]; then echo 'ERROR: STOP_ROS_GRACE_SECONDS must be positive.' >&2; exit 2; fi
kill -INT "$deploy_pid"
deadline=$((SECONDS + timeout_seconds))
while kill -0 "$deploy_pid" 2>/dev/null; do
  if (( SECONDS >= deadline )); then
    echo '[stop] ERROR: graceful shutdown timed out; inspect the controller log and hardware stop state.' >&2
    exit 1
  fi
  sleep 0.2
done
rm -f "$PID_FILE"
echo '[stop] Deployment exited; MODE_STOP has no hardware acknowledgment.'

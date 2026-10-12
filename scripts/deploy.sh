#!/usr/bin/env bash
set -Eeuo pipefail
source "$(dirname "${BASH_SOURCE[0]}")/runtime_common.sh"
mkdir -p "$REPO_ROOT/.runtime"
printf '%s\n' "$$" > "$REPO_ROOT/.runtime/deploy.pid"
exec ros2 launch quadruped_deploy deploy_ri_4438.launch.py \
  policy_root:="$POLICY_ROOT" policy_name:="$POLICY_NAME" "$@"

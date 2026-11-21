#!/usr/bin/env bash
# Source from an entrypoint; all hardware tools share the same local lock.
set -Eeuo pipefail
REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
CONFIG_ROOT="${SIM2REAL_CONFIG_ROOT:-$REPO_ROOT/config}"
ROBOT_NAME="${SIM2REAL_ROBOT_NAME:-ri_4530}"
ROBOT_ROOT="${SIM2REAL_ROBOT_ROOT:-$REPO_ROOT/robot/$ROBOT_NAME}"
# Legacy variable retained for external scripts; it now denotes the selected robot root.
POLICY_ROOT="${SIM2REAL_POLICY_ROOT:-$ROBOT_ROOT}"
POLICY_NAME="${SIM2REAL_POLICY_NAME:-trot_supermimic}"
if [[ ! -f "$REPO_ROOT/install/setup.bash" ]]; then
  echo "ERROR: missing install/setup.bash; run ./scripts/build.sh first." >&2; exit 1
fi
if [[ -n "${ROS_DISTRO:-}" && "$ROS_DISTRO" != humble ]]; then
  echo 'ERROR: open a clean terminal with ROS 2 Humble.' >&2; exit 1
fi
set +u
source "$REPO_ROOT/install/setup.bash"
set -u
if [[ "${ROS_DISTRO:-}" != humble ]]; then
  echo 'ERROR: this workspace was not built with ROS 2 Humble.' >&2; exit 1
fi
exec 9>"${XDG_RUNTIME_DIR:-/tmp}/quadruped-hardware-${UID}.lock"
flock -n 9 || { echo 'ERROR: another hardware tool is running; stop it first.' >&2; exit 1; }
cd "$REPO_ROOT"

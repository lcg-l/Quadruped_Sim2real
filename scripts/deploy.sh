#!/usr/bin/env bash
# 启动 HTDW-4438 四足部署 (IMU + 手柄 + RKNN 策略)
#
# 设备权限处理沿用 DreamWaQ ri_4438 部署工作区的做法：直接按内核枚举的
# /dev/ttyACM* 授权，不做设备身份校验。串口到 CANport 的映射由
# livelybot_serial 依据 robot/Serial_Type 的扫描顺序 + CANport serial_id 决定。
set -Eeuo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "$SCRIPT_DIR/.." && pwd)"
POLICY_ROOT="${SIM2REAL_POLICY_ROOT:-$REPO_ROOT/policy}"
POLICY_NAME="${SIM2REAL_POLICY_NAME:-himloco}"

prepare_device_permissions() {
	local devices=()
	local acm_devices=()

	shopt -s nullglob
	acm_devices=(/dev/ttyACM*)
	shopt -u nullglob

	devices+=("${acm_devices[@]}")
	[[ -e /dev/ttyS7 ]] && devices+=("/dev/ttyS7")
	[[ -e /dev/input/js0 ]] && devices+=("/dev/input/js0")

	if [[ ${#devices[@]} -eq 0 ]]; then
		echo "提示: 未检测到 /dev/ttyACM* /dev/ttyS7 /dev/input/js0, 跳过权限设置"
		return
	fi

	echo "设置设备权限: ${devices[*]}"

	if [[ $EUID -eq 0 ]]; then
		chmod 666 "${devices[@]}"
		return
	fi

	if command -v sudo >/dev/null 2>&1; then
		if sudo -n true 2>/dev/null; then
			sudo chmod 666 "${devices[@]}"
		else
			echo "警告: 当前用户没有免密 sudo，无法自动设置设备权限"
			echo "可手动执行: sudo chmod 666 ${devices[*]}"
		fi
	else
		echo "警告: 未找到 sudo，无法自动设置设备权限"
		echo "可手动执行: chmod 666 ${devices[*]}"
	fi
}

prepare_device_permissions

if [[ ! -f "$REPO_ROOT/devel/setup.bash" ]]; then
	echo "错误: 尚未生成 $REPO_ROOT/devel/setup.bash，请先编译工作区" >&2
	exit 1
fi

cd "$REPO_ROOT"
set +u
source "$REPO_ROOT/devel/setup.bash"
set -u

# A second deployment instance can open the same CDC-ACM interfaces and IMU
# port without an immediate open() error.  The two protocol streams then
# corrupt each other and commonly end in SIGABRT/SIGSEGV.  Refuse a duplicate
# launch before touching any hardware.
if command -v rosnode >/dev/null 2>&1 &&
   rosnode list 2>/dev/null | grep -qx '/quadruped_deploy_node'; then
	echo "错误: /quadruped_deploy_node 已在运行；请先执行 ./scripts/stop.sh" >&2
	exit 1
fi
if pgrep -f '[r]oslaunch quadruped_deploy deploy_htdw_4438.launch' >/dev/null 2>&1 ||
   pgrep -f '[q]uadruped_deploy_node' >/dev/null 2>&1; then
	echo "错误: 已检测到 quadruped_deploy 部署进程；请先执行 ./scripts/stop.sh" >&2
	exit 1
fi

roslaunch quadruped_deploy deploy_htdw_4438.launch \
	policy_root:="$POLICY_ROOT" policy_name:="$POLICY_NAME" "$@"

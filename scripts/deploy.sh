#!/usr/bin/env bash
# 启动 DreamWaQ ri_4438 四足部署 (IMU + 手柄 + RKNN 策略)
set -e
cd "$(dirname "$0")/.."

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

source devel/setup.bash
POLICY_PATH="${DREAMWAQ_RKNN_PATH:-$(pwd)/src/quadruped_deploy/policy/dreamwaq_ri_4438.rknn}"
export LD_LIBRARY_PATH="$(pwd)/rknn:${LD_LIBRARY_PATH:-}"
roslaunch quadruped_deploy deploy_ri_4438.launch policy_path:="$POLICY_PATH"

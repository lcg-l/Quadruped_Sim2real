#!/usr/bin/env bash
# 调零后查看 12 电机的版本和实际位置/速度/力矩
set -eo pipefail
cd "$(dirname "$0")/.."

prepare_device_permissions() {
    local devices=()
    local acm_devices=()

    shopt -s nullglob
    acm_devices=(/dev/ttyACM*)
    shopt -u nullglob

    devices+=("${acm_devices[@]}")

    if [[ ${#devices[@]} -eq 0 ]]; then
        echo "提示: 未检测到 /dev/ttyACM*, 跳过权限设置"
        return
    fi

    echo "设置电机串口权限: ${devices[*]}"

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
# 远端环境可能把 ROS console 设成只输出 ERROR，反馈信息全部是 INFO。
unset ROSCONSOLE_CONFIG_FILE
set +u
source devel/setup.bash
set -u
roslaunch quadruped_deploy feedback_htdw_4438.launch "$@"

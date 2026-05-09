#!/usr/bin/env bash
# 启动 HTDW-4438 四足部署 (IMU + 手柄 + RKNN 策略)
set -e
cd "$(dirname "$0")/.."
source devel/setup.bash
echo "提示: 需要设备权限. 如未授权:"
echo '  sudo chmod 666 /dev/ttyACM* /dev/ttyS7 /dev/input/js0'
roslaunch quadruped_deploy deploy_htdw_4438.launch

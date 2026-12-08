# 开发记录

## 2026-12-08 FSM 动作互锁与停止路径复核

状态：实现完成，等待 ROS 2 Humble 目标环境构建与带动力实机验收。

范围：

- 仅允许从 `TROT` 进入空翻、左右打滚、后腿支撑和反向姿态；`GET_UP` 只由 `TROT` 翻倒检测自动触发；
- 空翻准备、执行和恢复阶段锁定方向，左右打滚与起身执行期间忽略其他动作键；
- `HANDSTAND` 和 `INVERTED` 为持续策略，只接受各自组合键返回 `TROT`；
- 有限动作末帧发送后统一回 `TROT`，侧躺或仰躺持续 0.20 秒后自动进入 `GET_UP`；
- `BACK` 在所有非故障带电状态立即进入受控趴下，`Center/HOME` 在任意状态立即锁存 `FAULT_STOP`；
- 删除 `FAULT_SITTING` 与打滚终态等待分支，修复畸形 Joy 消息屏蔽急停和姿态策略切换目标剩余超时过短的问题；
- 更新 `docs/fsm.md`、部署说明和 `docs/images/FSM流程图.png`。
- 更新根目录 `README.md`，以简表列出全部手柄组合键、目标状态和全局停止操作。

已执行：

```text
g++ -std=c++17 -Wall -Wextra -Werror ... fsm_action_guard_test.cpp
FSM action guard checks passed

PYTHONPATH=src/quadruped_ble python3 -m pytest -q src/quadruped_ble/test
16 passed

PYTHONPATH=src/quadruped_config python3 -m pytest -q src/quadruped_config/test
5 passed

python3 -B -m py_compile ...
通过

git diff --check
通过
```

一次性验证源码与流程图源文件位于
`.artifacts/WF-RI4530-FSM-ACTION-GUARDS-20261208/`。验证覆盖动作入口、按键优先级、准备期方向锁定、
动作期间切换拒绝、Back/急停、许可丢失、有限动作回 TROT、翻倒自动 GET_UP 及持续姿态策略退出。
当前环境未执行完整 ROS 2 构建、硬件后端、串口/CAN 或带动力测试。

独立只读复核分别覆盖 FSM 事件优先级/动作互锁和部署节点输入/策略交接。首轮发现的 TROT 翻倒
事件竞态、有限动作失联改写、畸形 Joy 屏蔽急停及姿态策略切换剩余超时问题均已修复；复核最新版本
后未发现阻塞问题。

## 2026-11-28 小程序蓝牙包移植

状态：实现完成，等待安装 ROS 2 Humble 的环境执行完整构建和目标板验收。

范围：

- 新增 ROS 2 Humble `quadruped_ble` 包，保留 FFE0/FFE1/FFE2、小程序摇杆、WiFi、音量、改名和提示音；
- 删除新实现对 Foxy、`hightorque_*`、旧机器人关节、颈部、人脸、拖拽、调零、旧策略和电源板的依赖；
- 小程序动作改为发布 `/joy_msg`，复用四足部署 FSM 与安全门；
- 新增 `/quadruped/status`，回传 FSM 和运行健康状态；
- 新增 `control_input:=physical|ble`，避免实体手柄与蓝牙同时发布；
- 新增独立 `quadruped-ble.service` 管理脚本，完整保留原 `assets`。
- 新增每机控制令牌认证、部署状态陈旧检测和 `/joy_msg` 双发布者运行时拒绝机制。

已执行：

```text
PYTHONPATH=src/quadruped_ble python3 -m pytest -q src/quadruped_ble/test
16 passed

python3 -m py_compile ...
通过

bash -n scripts/deploy.sh scripts/service_manager.sh scripts/ble_start.sh scripts/ble_service_manager.sh
通过

git diff --check
通过
```

完整构建：

```text
./scripts/build.sh
ERROR: install ROS 2 Humble on Ubuntu 22.04 first (see README.md).
```

当前环境未安装 ROS 2 Humble，构建脚本在编译前退出。未执行 BlueZ、NetworkManager、音频、目标板和带动力实机验证。

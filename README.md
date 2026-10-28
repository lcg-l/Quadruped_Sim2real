# Sim2real Master

ri_4438 四足机器人的 ROS 2 Humble 实机部署工作区。运行时由 1 kHz 电机控制循环、
50 Hz 策略循环、生命周期状态机和独立安全监视组成，策略推理由 RKNN 后端执行。

## 目录

```text
Sim2real_master/
├── policy/
│   ├── devices.yaml                 # 电机串口、IMU、手柄设备
│   ├── joy.yaml                     # 手柄映射与运行时速度映射
│   ├── ri_4438_hardware.yaml        # 电机拓扑、关节映射、增益与限位
│   ├── safety.yaml                  # 反馈超时、IMU 与停止策略
│   ├── registry.yaml                # 可用策略和默认策略
│   ├── himloco/
│       ├── config.yaml              # HIM 张量、历史、关节与动作契约
│       ├── metadata.yaml            # 转换产物信息和哈希
│       ├── policy.onnx              # 当前训练导出的模型
│       ├── policy_compatible.onnx   # 兼容图：展开 ReduceL2、化简观测裁剪（不改权重）
│       └── policy.rknn              # RK3588 运行模型
│   └── flip/
│       ├── config.yaml              # Flip Tracking 输入、参考帧和控制参数
│       ├── metadata.yaml            # Flip 转换产物、合同和哈希
│       ├── backflip.onnx            # 原始后空翻导出模型
│       ├── flip_action.onnx         # 提取出的 action-only ONNX
│       ├── flip.rknn                # RK3588 运行模型
│       └── backflip_reference.csv   # NPZ 转换后的 131 帧参考数据
├── scripts/
│   ├── build_humble.sh              # Humble 原生构建
│   ├── deploy.sh                    # 启动 IMU、手柄和部署节点
│   ├── feedback.sh                  # 读取电机状态
│   ├── set_zero.sh                  # 写入电机电气零位
│   └── stop.sh                      # 停止部署进程
├── tools/model_convert/             # HIM/RUN ONNX/RKNN 转换和合同校验
├── tools/flip_policy/               # Flip 专用 NPZ/ONNX/RKNN 工具
└── src/
    ├── quadruped_deploy/            # 实机协调节点与 launch
    ├── quadruped_flip_policy/       # Flip Tracking 独立 RKNN 运行器
    ├── quadruped_policy/            # 观测、历史和推理后端
    ├── quadruped_fsm/               # 生命周期状态机
    ├── livelybot_serial/            # UART/CAN-FD 电机 SDK
    ├── livelybot_bringup/           # 调零与反馈工具
    └── yesense_imu/                 # Yesense IMU 驱动
```

共享设备、手柄、硬件和安全配置只保存在 `policy/` 根目录。HIM/RUN 是通过
`policy/registry.yaml` 选择的主行走策略；Flip 是随部署节点加载的专用特技策略，
不作为 `policy_name` 切换，也不复用 HIM 的 `[1,282]` 输入合同。

HIM/RUN 使用 `policy.onnx`、`policy_compatible.onnx` 和 `policy.rknn`；Flip 使用
`backflip.onnx`、`flip_action.onnx`、`flip.rknn`、`backflip_reference.csv` 和
`metadata.yaml`。两套转换链路和运行器相互独立。

当前 `himloco` bundle 使用 Toolkit2 2.3.2，板端 Runtime 已更新到 2.3.2，
配套驱动为 0.9.8。已通过 1206 帧无动力回放验证；版本、来源及校验信息见
`rknn/runtime_version.json`。模型转换图是当前模型的可复现输入，需与原始模型、
RKNN 和 metadata 一同保留。
旧模型专用的 MuJoCo domain replay 脚本和固定回放数据已移除；当前模型校验使用
`tools/model_convert` 中的合同、golden 向量和板端回放工具。

## 构建

目标环境为 **Ubuntu 22.04 + ROS 2 Humble**；部署板为 RK3588 ARM64。
先按 [官方文档](https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debs.html)
安装 ROS 2 Humble 并配置软件源，再安装工程依赖：

```bash
sudo apt install ros-humble-ros-base python3-colcon-common-extensions python3-rosdep \
  build-essential cmake libserialport-dev libboost-thread-dev python3-yaml
source /opt/ros/humble/setup.bash
sudo rosdep init  # 仅首次初始化时执行
rosdep update --rosdistro humble
rosdep install --from-paths src --ignore-src --rosdistro humble -r -y
./build.sh --test
source install/setup.bash
```

`./scripts/build_humble.sh` 是相同入口，支持 `--dry-run`、`--build-type Debug`、
`--cmake-arg '-DNAME=value'`。构建产物位于 `build/`、`install/`、`log/`。
切换自旧分支时应使用干净的构建目录，不要复用 catkin 缓存。
x86_64 默认关闭 RKNN，只用于开发、诊断和测试；ARM64 自动启用仓库中的 RKNN runtime。
可用 `--cmake-arg -DQUADRUPED_POLICY_USE_RKNN=OFF` 显式关闭推理。

提供 Ubuntu 22.04/Humble 容器构建和 CI（不连接硬件）：

```bash
docker build -f docker/Dockerfile.humble -t quadruped:humble .
```

迁移接口变化、验证范围见 [ROS 2 迁移说明](docs/ros2_migration.md)。

安装阶段会把仓库根 `policy/` 完整安装到
`share/quadruped_deploy/policy/`。若单独构建包，可用
`-DSIM2REAL_POLICY_SOURCE_DIR=/path/to/policy` 指定策略树。

## 运行

首次运行前，核实 `policy/devices.yaml` 的串口稳定路径、`serial_id` 与 CAN 端口映射，
以及手柄 `dev` 路径。当前配置使用 `robot.Serial_Ports` 显式绑定四路串口。
用户需要串口和手柄事件设备读取权限（通常加入 `dialout,input` 组后重新登录）。
执行器和 RL 验证 gate 默认全部关闭；迁移不会自动启用它们。
`deploy.sh`、`feedback.sh`、`set_zero.sh` 通过共享文件锁避免脚本间同时占用硬件。

```bash
./scripts/deploy.sh
./scripts/stop.sh
```

源码态脚本会解析仓库根并显式传入 `policy_root` 和 `policy_name`。默认策略是
`himloco`；可通过环境变量选择另一个已注册策略：

```bash
SIM2REAL_POLICY_NAME=himloco ./scripts/deploy.sh
```

安装态直接启动 launch 时，默认从包 share 目录解析策略树：

```bash
ros2 launch quadruped_deploy deploy_ri_4438.launch.py policy_name:=himloco
```

### 手柄快速操作

主部署 launch 会启动自动识别手柄模式的适配器，不要在部署运行时再次启动
`joy_teleop.launch.py`。首次测试时应让机器人保持机械支撑，并确认物理急停或断能装置可用。

当前模式控制使用“两只扳机作为安全组合键”：统一输入中 LT、RT 松开为 0，按到底为 1，超过 `0.5` 视为按下。操作顺序如下：

| 当前状态 | 操作 | 结果 |
| --- | --- | --- |
| `IDLE` | 按住 LT+RT，再按住 Start；看到状态变化后松开 | 约 3 秒进入 `STAND` |
| `STAND` | 按住 LT+RT，按一下 LB 后松开 | 进入 `RUN`，开始使用策略 |
| `RUN` | 左摇杆上下/左右、右摇杆左右 | 前后、横向、偏航速度控制 |
| `RUN` | 按住 LT+RT，按一下 LB 后松开 | 进入 `FLIP` 准备态 |
| `FLIP` | 按住 LT+RT，按一下 LB 后松开 | 返回 `RUN` |
| 任意非故障状态 | 按住 LT+RT，再按住 RB | 约 3 秒完成趴下并进入 `SIT` |
| 任意运行状态 | 按 `Center` 或 `Back` | 软件停止并回到 `IDLE` |

进入 `FLIP` 准备态后，按住 LT+RT 再按 A 触发新的后空翻 Tracking 策略；动作完成后仍停留在
`FLIP` 准备态。B/X/Y 当前只保留方向事件桩，不执行动作。旧 Stage_Wise 轨迹说明保留为历史资料，
不属于当前后空翻运行链路。详见 [Flip 策略部署说明](docs/flip_policy_deployment.md) 和
[Stage_Wise 历史说明](docs/stage_wise_flips.md)。
十字键和左摇杆点击不参与模式切换；右摇杆点击是备用停止。`Home`/`Back` 只是软件停止，
不能代替物理急停。

启动后可用下面的命令确认手柄映射和速度命令：

```bash
ros2 topic echo /joy_msg
ros2 topic echo /cmd_vel
```

更完整的状态机、安全门和停机流程见
[控制器安装与操作文档](docs/controller_installation_and_operation.md)；当前默认配置的
执行器验证 gate 为关闭状态，只允许诊断，不会接受站立或策略动作请求。

调零和只读反馈入口：

```bash
./scripts/set_zero.sh
./scripts/feedback.sh --once
```

调零会改变电机电气零位。执行前需把机器人摆到
`policy/ri_4438_hardware.yaml` 的 `motor_zero_angles` 对应姿态，并确保没有其他
进程占用电机串口。

## HIM 策略契约

当前 HIM profile 使用 `obs_history [1,282] -> actions [1,12]`。单帧 47 维、六帧
`frame_major_current_first` 历史，关节顺序是 FL、FR、RL、RR，每条腿依次为
hip、thigh、calf。部署节点从 launch 接收以下节点参数：

- `policy_name`
- `policy_config_path`
- `policy_model_path`
- `policy_metadata_path`

profile、metadata、ONNX 和 RKNN 必须来自同一个策略目录。模型转换与验证命令见
[控制器安装与操作文档](docs/controller_installation_and_operation.md)。

运行时诊断见 [诊断指南](docs/runtime_diagnostics.md)，系统接口与已知限制见
[架构说明](docs/architecture.md)。

## Flip 策略简述

Flip Tracking 模型使用单帧 `float32 [1,69] -> [1,12]`，不使用 HIM 的历史窗口、速度命令
或 `quadruped_policy` 的 282 维输入。运行器在策略外加载 131 帧、50 Hz 的参考 CSV，构造参考关节角/速度、
参考基座姿态、实际 IMU 角速度、实际关节状态和上一动作；网络输出经
`default_joint_position + action_scale * action` 转为关节目标。

转换和验证命令见 [Flip 策略工具](tools/flip_policy/README.md)。完整的输入布局、文件清单、状态流程和验收边界见
[Flip 策略部署说明](docs/flip_policy_deployment.md)。

手柄支持北通 BFM/DInput 与 XInput 自动识别、模式切换和热插拔。同一实体按键保持相同功能，
不需要随模式修改 `policy/joy.yaml`。用 `ros2 topic echo /joystick_mode` 查看当前模式。
其他设备布局可在停止部署后运行
`python3 src/quadruped_deploy/scripts/joystick_adapter.py --calibrate`，完成一次校准后自动识别。
详见操作文档第 12.3 节。

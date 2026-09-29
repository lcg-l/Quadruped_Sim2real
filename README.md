# Sim2real Master

HTDW-4438 四足机器人的 ROS1 Noetic 实机部署工作区。运行时由 1 kHz 电机控制循环、
50 Hz 策略循环、生命周期状态机和独立安全监视组成，策略推理由 RKNN 后端执行。

## 目录

```text
Sim2real_master/
├── policy/
│   ├── devices.yaml                 # 电机串口、IMU、手柄设备
│   ├── joy.yaml                     # 手柄映射与运行时速度映射
│   ├── htdw_4438_hardware.yaml      # 电机拓扑、关节映射、增益与限位
│   ├── safety.yaml                  # 反馈超时、IMU 与停止策略
│   ├── registry.yaml                # 可用策略和默认策略
│   └── himloco/
│       ├── config.yaml              # HIM 张量、历史、关节与动作契约
│       ├── metadata.yaml            # 转换产物信息和哈希
│       ├── policy.onnx              # 当前训练导出的模型
│       ├── policy_compatible.onnx   # 兼容图：展开 ReduceL2、化简观测裁剪（不改权重）
│       └── policy.rknn              # RK3588 运行模型
├── scripts/
│   ├── build_noetic.sh              # Noetic 原生或容器构建
│   ├── deploy.sh                    # 启动 IMU、手柄和部署节点
│   ├── feedback.sh                  # 读取电机状态
│   ├── set_zero.sh                  # 写入电机电气零位
│   └── stop.sh                      # 停止部署进程
├── tools/model_convert/             # ONNX/RKNN 转换和合同校验
└── src/
    ├── quadruped_deploy/            # 实机协调节点与 launch
    ├── quadruped_policy/            # 观测、历史和推理后端
    ├── quadruped_fsm/               # 生命周期状态机
    ├── livelybot_serial/            # UART/CAN-FD 电机 SDK
    ├── livelybot_bringup/            # 调零与反馈工具
    └── yesense_imu/                 # Yesense IMU 驱动
```

共享设备、手柄、硬件和安全配置只保存在 `policy/` 根目录。每个模型使用独立子目录；
新增模型时，在 `policy/registry.yaml` 注册同名目录，并提供固定文件名
`config.yaml`、`metadata.yaml`、`policy.onnx`、`policy_compatible.onnx` 和
`policy.rknn`。

当前 `himloco` bundle 已用 Toolkit2 1.6.0 生成，并通过主机侧合同、CPU 和
simulator parity 验证；RK3588 板端 `rknn_init` 和实际驱动兼容性仍需单独确认。

## 构建

目标环境是 Ubuntu 20.04、ROS1 Noetic 和 RK3588。开发机可先检查容器构建命令：

```bash
./scripts/build_noetic.sh --dry-run
./scripts/build_noetic.sh
```

目标板已有 Noetic 时可执行：

```bash
./scripts/build_noetic.sh --native
```

安装阶段会把仓库根 `policy/` 完整安装到
`share/quadruped_deploy/policy/`。若单独构建包，可用
`-DSIM2REAL_POLICY_SOURCE_DIR=/path/to/policy` 指定策略树。

## 运行

首次运行前，电机串口按参考项目通过 `robot/Serial_Type: /dev/ttyACM` 枚举并由
硬件 YAML 的 `serial_id` 映射；手柄仍需把 `policy/devices.yaml` 中的
`/dev/input/by-id/CONFIGURE_GAMEPAD-joystick` 替换为实机稳定路径。校验器遇到
设备缺失或歧义会拒绝启动。默认配置中的命令协议、反馈 mode、力矩限制、watchdog、
板端 RKNN 和 RL 增益验证 gate 均为 `false`，所以默认只允许诊断，不允许执行器使能或
进入 RL。安全监视循环由 `policy/safety.yaml` 配置为 50 Hz。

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
roslaunch quadruped_deploy deploy_htdw_4438.launch policy_name:=himloco
```

### 手柄快速操作

主部署 launch 会同时启动 F710 手柄节点和按键映射，不要在部署运行时再次启动
`joy_teleop.launch`。首次测试时应让机器人保持机械支撑，并确认物理急停或断能装置可用。

当前模式控制使用“两只扳机作为安全组合键”：配置中 LT、RT 按下时的轴值应小于
`-0.5`。操作顺序如下：

| 当前状态 | 操作 | 结果 |
| --- | --- | --- |
| `IDLE` | 按住 LT+RT，再按住 Start；看到状态变化后松开 | 约 3 秒进入 `STAND` |
| `STAND` | 按住 LT+RT，按一下 LB 后松开 | 进入 `RUN`，开始使用策略 |
| `RUN` | 左摇杆上下/左右、右摇杆左右 | 前后、横向、偏航速度控制 |
| `RUN` | 按住 LT+RT，按一下 LB 后松开 | 退出策略，回到 `STAND` |
| 任意非故障状态 | 按住 LT+RT，再按住 RB | 约 3 秒完成趴下并进入 `SIT` |
| 任意运行状态 | 按 `Center` 或 `Back` | 软件停止并回到 `IDLE` |

`A/B/X/Y`、十字键和左右摇杆按下当前不参与模式切换。`Center`/`Back` 只是软件停止，
不能代替物理急停。

启动后可用下面的命令确认手柄映射和速度命令：

```bash
rostopic echo /joy_msg
rostopic echo /cmd_vel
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
`policy/htdw_4438_hardware.yaml` 的 `motor_zero_angles` 对应姿态，并确保没有其他
进程占用电机串口。

## HIM 策略契约

当前 HIM profile 使用 `obs_history [1,282] -> actions [1,12]`。单帧 47 维、六帧
`frame_major_current_first` 历史，关节顺序是 FL、FR、RL、RR，每条腿依次为
hip、thigh、calf。部署节点从 launch 接收以下私有参数：

- `policy_name`
- `policy_config_path`
- `policy_model_path`
- `policy_metadata_path`

profile、metadata、ONNX 和 RKNN 必须来自同一个策略目录。模型转换与验证命令见
[控制器安装与操作文档](docs/controller_installation_and_operation.md)。

运行时诊断见 [诊断指南](docs/runtime_diagnostics.md)，系统接口与已知限制见
[架构说明](docs/architecture.md)。

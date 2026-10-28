# ri_4438 Sim2Real 项目架构说明

> **安全声明（必须先读）**：本文是静态架构说明，不代表项目已经构建通过、仿真通过或完成实机验证。当前状态禁止
> 据此直接给机器人上电；任何实机操作都必须另行配置独立的硬件 E-stop，并在架空/支撑条件下完成，确认机械/软件
> 限位和所有电机、串口、IMU、供电状态后再由人工检查和授权。软件 `Center`、`FAULT_STOP`、`MODE_STOP` 或 UART
> drain 都不能替代物理急停、支撑和人工监护。

本文说明当前仓库中已经落地的 ROS 2/ament 四足实车部署架构。内容依据仓库源码、配置和 launch 文件整理；ROS 2 迁移更新于 2026-10-12。文档描述的是代码结构和接口
契约，不代表已经完成仿真或实机验证；构建与无硬件测试结果见 [迁移说明](ros2_migration.md)，机器人执行仍需实机验收。

## 1. 项目定位与目标运行环境

### 1.1 定位

本项目是面向 ri_4438 四足机器人的精简 sim-to-real 部署工作区。核心路径是：

1. 从 Yesense IMU、手柄和可选的外部 `/cmd_vel` 获取观测/指令；
2. 在 `quadruped_deploy_node` 中执行生命周期 FSM、观测拼接、RKNN 策略推理、PD 目标生成和安全监测；
3. 通过 `livelybot_serial` 将 12 个关节的目标位置、Kp/Kd 和前馈项发送到 CAN-FD 电机链路；
4. 将电机反馈转换为策略使用的 URDF 关节坐标，并以 ROS Topic 发布状态和目标。

部署节点是高层协调器；`quadruped_fsm` 和 `quadruped_policy` 是可在主机侧测试的轻量 C++ 库，硬件访问集中在
`quadruped_deploy/src/robot_backend.cpp` 的 `RobotBackend` 中。策略不是在仓库内训练，而是以外部模型文件加载。

### 1.2 目标环境和设备

| 项目 | 当前契约/默认值 | 依据 |
| --- | --- | --- |
| ROS/构建 | ROS 2 Humble、ament/colcon、C++17；`./build.sh` 使用 Release 配置 | [`build.sh`](../build.sh)、[`src/quadruped_deploy/CMakeLists.txt`](../src/quadruped_deploy/CMakeLists.txt) |
| 目标计算平台 | Rockchip RK3588/RK3588S；ARM 构建时启用 RKNN 运行时 | [`README.md`](../README.md)、[`src/quadruped_policy/CMakeLists.txt`](../src/quadruped_policy/CMakeLists.txt)、[`rknn/`](../rknn/) |
| 电机串口 | 默认使用 devices.yaml 的四路 by-id 稳定绑定，波特率 4,000,000；仍支持显式配置 Serial_Type 前缀发现 | [`policy/ri_4438_hardware.yaml`](../policy/ri_4438_hardware.yaml)、[`src/livelybot_serial/src/hardware/robot.cc`](../src/livelybot_serial/src/hardware/robot.cc) |
| IMU 串口 | 主 launch 默认 `/dev/ttyS7`、460800 baud | [`src/quadruped_deploy/launch/deploy_ri_4438.launch.py`](../src/quadruped_deploy/launch/deploy_ri_4438.launch.py) |
| 手柄设备 | 显式 `/dev/input/by-id` 路径；当前仍是 `CONFIGURE_GAMEPAD-joystick` 占位值 | [`policy/devices.yaml`](../policy/devices.yaml) |
| 硬件协议 | 一块 CAN board、四个 CAN port、每个 port 三个电机；CAN 类型为 `CAN-FD BRS`，由 UART 承载 | [`policy/ri_4438_hardware.yaml`](../policy/ri_4438_hardware.yaml) |

仓库使用 Ubuntu 22.04/ROS 2 Humble 原生构建路径：[`build.sh`](../build.sh) 统一调用
[`scripts/build_humble.sh`](../scripts/build_humble.sh)。需要预先安装 `/opt/ros/humble`
和 `python3-colcon-common-extensions`；构建成功不代替 RK3588 实机验证。

## 2. 系统总体框架

下面的图只画当前主部署链路；`livelybot_serial` 内部的接收线程和 CAN 对象层在第 8 节展开。

```mermaid
flowchart LR
    IMU_HW["Yesense IMU\n/dev/ttyS7"] --> IMU_NODE["yesense_imu_node"]
    JOY_HW["手柄\n/dev/input/by-id"] --> JOY_NODE["joystick_adapter.py"]
    JOY_NODE --> TELEOP["joy_teleop"]
    IMU_NODE -- "/imu/data\nsensor_msgs/Imu" --> DEPLOY["quadruped_deploy_node\nDeployNode"]
    TELEOP -- "/cmd_vel\ngeometry_msgs/Twist" --> DEPLOY
    TELEOP -- "/joy_msg\nsim2real_msg/Joy" --> DEPLOY
    MODEL["HIM/RUN RKNN\nobs_history [1,282] -> actions [1,12]"] --> DEPLOY
    FLIP_MODEL["Flip RKNN\nobs [1,69] -> actions [1,12]\n+ reference CSV"] --> DEPLOY
    DEPLOY --> FSM["FSM + safety\nrclcpp::WallRate soft target: PD 1000 Hz / policy 50 Hz"]
    FSM -- "targets + Kp/Kd" --> BACKEND["RobotBackend"]
    BACKEND --> SDK["livelybot_serial::robot\nUART/CAN-FD"]
    SDK --> MOTORS["12 个 4438_30 电机"]
    SDK -- "motor feedback" --> BACKEND
    DEPLOY -- "qd_motor_state\nsensor_msgs/JointState" --> STATE_TOPIC["状态 Topic"]
    DEPLOY -- "qd_motor_target\nsensor_msgs/JointState" --> TARGET_TOPIC["目标 Topic"]
```

主 launch 是 [`src/quadruped_deploy/launch/deploy_ri_4438.launch.py`](../src/quadruped_deploy/launch/deploy_ri_4438.launch.py)：先加载
硬件参数，再启动 IMU、手柄映射和部署节点。手柄使用本包的 `joystick_adapter.py`（rclpy + Linux evdev），`quadruped_deploy/package.xml` 已声明运行依赖。

## 3. 核心包和目录职责

| 路径 | 职责 | 关键接口/入口 |
| --- | --- | --- |
| [`src/quadruped_deploy/`](../src/quadruped_deploy/) | 实车部署协调层：参数、FSM、五条工作线程、HIM/Flip 策略和硬件适配 | [`src/quadruped_deploy/src/quadruped_deploy_node.cpp`](../src/quadruped_deploy/src/quadruped_deploy_node.cpp)、[`policy/`](../policy/)、`launch/` |
| [`src/quadruped_fsm/`](../src/quadruped_fsm/) | 与 ROS/硬件无关的生命周期 FSM、手柄边沿解释和有限姿态插值 | [`include/quadruped_fsm/fsm_types.h`](../src/quadruped_fsm/include/quadruped_fsm/fsm_types.h)、[`src/control_state_machine.cpp`](../src/quadruped_fsm/src/control_state_machine.cpp) |
| [`src/quadruped_policy/`](../src/quadruped_policy/) | HIM/RUN 的 47 维观测帧、6 帧历史、RKNN runner 和模型张量契约 | [`include/quadruped_policy/policy_types.h`](../src/quadruped_policy/include/quadruped_policy/policy_types.h)、[`src/quadruped_policy/src/observation_builder.cpp`](../src/quadruped_policy/src/observation_builder.cpp) |
| [`src/quadruped_flip_policy/`](../src/quadruped_flip_policy/) | Flip Tracking 的 69 维观测、131 帧参考数据和独立 RKNN runner | [`include/quadruped_flip_policy/flip_rknn_policy_runner.h`](../src/quadruped_flip_policy/include/quadruped_flip_policy/flip_rknn_policy_runner.h)、[`src/quadruped_flip_policy/src/flip_rknn_policy_runner.cpp`](../src/quadruped_flip_policy/src/flip_rknn_policy_runner.cpp) |
| [`src/livelybot_serial/`](../src/livelybot_serial/) | 电机 SDK：UART 收发、CRC、CAN board/port/motor 拓扑、反馈和停止/发送 | [`src/hardware/robot.cc`](../src/livelybot_serial/src/hardware/robot.cc)、[`src/lively_serial.cc`](../src/livelybot_serial/src/lively_serial.cc) |
| [`src/serial/`](../src/serial/) | 通用串口库，被 `livelybot_serial` 和 IMU 驱动使用 | [`src/serial/`](../src/serial/) |
| [`src/yesense_imu/`](../src/yesense_imu/) | Yesense 串口驱动及 ROS IMU/原始数据 Topic | [`src/yesense_driver.cpp`](../src/yesense_imu/src/yesense_driver.cpp)、`msg/`、`launch/` |
| [`src/sim2real_msg/`](../src/sim2real_msg/) | 手柄模式输入消息 `sim2real_msg/Joy` | [`msg/Joy.msg`](../src/sim2real_msg/msg/Joy.msg) |
| [`src/livelybot_msg/`](../src/livelybot_msg/) | 电机、低层命令/状态和 IMU 消息定义；部署主路径主要使用标准消息 | [`msg/`](../src/livelybot_msg/msg/) |
| [`src/livelybot_bringup/`](../src/livelybot_bringup/) | 只读反馈、版本查询和电机调零工具 | [`src/motor_feedback.cpp`](../src/livelybot_bringup/src/motor_feedback.cpp)、[`src/motor_set_zero.cpp`](../src/livelybot_bringup/src/motor_set_zero.cpp) |
| [`tools/model_convert/`](../tools/model_convert/) | HIM/RUN PT/ONNX 到 RKNN 的转换和严格模型契约检查 | [`convert_model.sh`](../tools/model_convert/convert_model.sh)、[`model_contract.py`](../tools/model_convert/model_contract.py) |
| [`tools/flip_policy/`](../tools/flip_policy/) | Flip 专用 NPZ/CSV、ONNX action-only 提取和 RKNN 转换 | [`convert_flip_model.sh`](../tools/flip_policy/convert_flip_model.sh)、[`flip_model_contract.py`](../tools/flip_policy/flip_model_contract.py) |
| [`actions/`](../actions/) | 关键帧动作头文件候选；当前未接入部署节点 | [`action_sequence.h`](../actions/action_sequence.h)、[`quadruped_jump.h`](../actions/quadruped_jump.h)、[`quadruped_stair_step.h`](../actions/quadruped_stair_step.h) |
| [`scripts/`](../scripts/) | 构建、部署、停止、调零、反馈的运维入口 | [`deploy.sh`](../scripts/deploy.sh)、[`build_humble.sh`](../scripts/build_humble.sh) |

## 4. ROS 节点、Topic 和消息类型

### 4.1 主部署接口

| 节点 | 方向 | Topic | 消息类型 | 用途 |
| --- | --- | --- | --- | --- |
| `quadruped_deploy_node` | 订阅 | `/imu/data` | `sensor_msgs/msg/Imu` | 取四元数、角速度，并计算策略使用的投影重力；安全线程检查新鲜度和重力范数 |
| `quadruped_deploy_node` | 订阅 | `/joy_msg` | `sim2real_msg/Joy` | 手柄轴和按键；部署节点将触发器阈值化，交给参考项目的 Start/RB/LB 模式 FSM |
| `quadruped_deploy_node` | 订阅 | `/cmd_vel` | `geometry_msgs/msg/Twist` | 外部速度命令；`linear.x/y`、`angular.z` 被限幅，可作为手柄命令失效时的回退 |
| `quadruped_deploy_node` | 发布 | `qd_motor_state`（默认解析为 `/qd_motor_state`） | `sensor_msgs/msg/JointState` | `rclcpp::WallRate` 软目标 10 Hz，发布 12 个关节的反馈位置/速度 |
| `quadruped_deploy_node` | 发布 | `qd_motor_target`（默认解析为 `/qd_motor_target`） | `sensor_msgs/msg/JointState` | `rclcpp::WallRate` 软目标 10 Hz，发布 12 个关节目标位置 |

对应代码在 [`quadruped_deploy_node.cpp`](../src/quadruped_deploy/src/quadruped_deploy_node.cpp) 的 `init()`、`onImu()`、
`onJoy()`、`onCmdVel()` 和 `logLoop()` 中；消息定义见 [`Joy.msg`](../src/sim2real_msg/msg/Joy.msg)。部署节点使用
`rclcpp::executors::MultiThreadedExecutor（2 个线程）` 处理订阅回调，五条控制/监测线程不通过 ROS Timer 驱动。

### 4.2 launch 中的外围节点和 Topic

| 节点/组件 | 主要 Topic | 消息类型 | 说明 |
| --- | --- | --- | --- |
| `yesense_imu_node` | `imu/data` | `sensor_msgs/msg/Imu` | 主部署输入；由 [`yesense_driver.cpp`](../src/yesense_imu/src/yesense_driver.cpp) 发布 |
| `yesense_imu_node` | `pose`、`imu/marker`、`imu/paths` | `geometry_msgs/msg/PoseStamped`、`visualization_msgs/Marker`、`nav_msgs/Path` | 可视化/路径辅助输出 |
| `yesense_imu_node` | `imu/original_data`、`yesense/all_data` | `yesense_imu/YesenseImuAllData` | 原始/组合 IMU 数据 |
| `yesense_imu_node` | `yesense/gnss_data`、`yesense/gps_data`、`yesense/imu_status`、`yesense/sensor_data`、`yesense/command_resp` | 对应 `YesenseImuGnssData`、`YesenseImuGpsData`、`YesenseImuStatus`、`YesenseImuSensorData`、`YesenseImuCmdResp` | 驱动的扩展输出，不是当前策略输入 |
| `joy_teleop` | `/joy` | `sensor_msgs/msg/Joy` | 本包 evdev 适配器提供原始手柄消息 |
| `joy_teleop` | `/cmd_vel`、`/joy_msg` | `geometry_msgs/msg/Twist`、`sim2real_msg/Joy` | [`policy/joy.yaml`](../policy/joy.yaml) 定义轴/按键映射 |
| SDK 内部 `livelybot_serial::robot` | `error_joint_states` | `sensor_msgs/msg/JointState` | SDK 自带的 `rclcpp::WallRate` 软目标 10 Hz 反馈发布线程；主部署接口仍以 `RobotBackend` 读值为准 |

`livelybot_msg` 中的 `LowCmd`/`MotorCmd`/`HighState` 等消息仍保留，但主部署节点直接调用
`livelybot_serial::robot`，没有以这些消息作为当前电机控制总线。参见 [`src/livelybot_msg/msg/`](../src/livelybot_msg/msg/)。

## 5. DeployNode 内部并发关系

### 5.1 线程图

```mermaid
flowchart TD
    CB["ROS callbacks\nAsyncSpinner 2"]
    IMU["imu_mutex_\nangular_velocity + projected_gravity"]
    CMD["command_mutex_\njoystick/external command + timestamp"]
    CB --> IMU
    CB --> CMD

    subgraph DN["quadruped_deploy_node / DeployNode"]
        PD["PD loop\nrclcpp::WallRate soft target 1000 Hz"]
        RL["HIM policy loop\nrclcpp::WallRate soft target 50 Hz"]
        FLIP["Flip policy loop\nrclcpp::WallRate soft target 50 Hz"]
        SAFE["Safety monitor\nrclcpp::WallRate soft target 50 Hz"]
        LOG["Log/publish loop\nrclcpp::WallRate soft target 10 Hz"]
        FSM["FSM + policy_generation"]
        TARGET["target_mutex_\ntarget + hold_target"]
        JOINT["joint_mutex_\nposition + velocity"]
        POLICY["policy_mutex_\nhistory + last_action + elapsed"]
        IO["hardware_io_mutex_\nRobotBackend"]
        PD --> JOINT
        PD --> TARGET
        PD --> IO
        RL --> JOINT
        RL --> IMU
        RL --> CMD
        RL --> POLICY
        RL --> TARGET
        FLIP --> IMU
        FLIP --> JOINT
        FLIP --> TARGET
        SAFE --> FSM
        SAFE --> IO
        LOG --> JOINT
        LOG --> TARGET
        LOG --> PUB["qd_motor_state / qd_motor_target"]
        FSM --> POLICY
        FSM --> TARGET
    end
    IMU --> RL
    CMD --> RL
    IO --> HW["UART + CAN-FD + 12 motors"]
    HW --> JOINT
```

### 5.2 各循环的职责和时序

| 循环 | `rclcpp::WallRate` 软目标频率 | 主要动作 | 共享数据/安全边界 |
| --- | ---: | --- | --- |
| `pdLoop()` | `rclcpp::WallRate` 软目标 1000 Hz | 读取电机反馈；按 FSM 选择失能、保持、起立/趴下插值、站立或 RL 目标；检查 generation 后发送位置/Kp/Kd | 写 `joint_position_`/`joint_velocity_`；读 `target_`；通过 `hardware_io_mutex_` 与停止操作互斥 |
| `rlLoop()` | `rclcpp::WallRate` 软目标 50 Hz | 仅在 `RL_ACTIVE` 且模型 ready 时读取反馈/IMU/速度命令，构造 47 维帧，推进历史，调用 HIM RKNN，转换动作为目标 | 受 `policy_mutex_` 保护；写 `target_` 和 `last_action_`；FSM generation 变化时丢弃旧推理结果 |
| `flipLoop()` | `rclcpp::WallRate` 软目标 50 Hz | 仅在 `FLIP_ACTIVE` 且动作运行时同步反馈/IMU，读取下一参考帧，构造 69 维观测，调用 Flip RKNN，更新目标；完成 131 帧后通知 FSM 返回 FLIP 准备态 | 受 `flip_policy_mutex_` 保护；参考数据在运行器中按帧推进；同步超时/推理失败请求硬件故障 |
| `motorMonitorLoop()` | `rclcpp::WallRate` 软目标 50 Hz（`safety/monitor_hz`） | 检查电机反馈时间戳/位置/速度和 IMU 新鲜度/角速度/投影重力；更新健康原子并触发 FSM fault | 安全失败进入 `FAULT_STOP`，调用有界 `stop_and_flush` |
| `logLoop()` | `rclcpp::WallRate` 软目标 10 Hz | 复制共享反馈和目标，发布两个 `sensor_msgs/msg/JointState` | 只读 `joint_mutex_`、`target_mutex_`，不直接触碰 SDK |

这里的 1000/50/50/50/10 Hz 分别是 PD、HIM 策略、Flip 策略、安全和日志循环的 `rclcpp::WallRate` 软目标频率，不是实时 deadline。当前没有证据表明线程具有实时
优先级、最坏情况执行时间或端到端延迟上界，也没有独立 watchdog 在循环超时后切断硬件；调度抖动、推理耗时、串口阻塞
和系统负载都可能使实际周期偏离目标。

回调线程的写入关系是：`onImu()` 写 IMU 快照，`onJoy()` 写手柄命令并派发边沿事件，`onCmdVel()` 写外部命令。
手柄/外部命令超过 `command/timeout_sec`（当前 0.20 s）后，策略看到零速度命令。`target_mutex_` 使 `rclcpp::WallRate` 软目标 50 Hz
策略生产者与 `rclcpp::WallRate` 软目标 1000 Hz PD 消费者之间只交换完整的数组；`policy_generation_` 防止 FSM 切换期间的旧动作落到电机上。

在单个 `quadruped_deploy_node` 进程内，`RobotBackend` 负责持有该进程创建的 `livelybot_serial::robot`，正常发送和软件停止
共用 `hardware_io_mutex_`；但这不是跨进程串口独占，也没有阻止其他工具节点同时创建 SDK 实例。`stop_and_flush()` 可能因
`tx_mutex_`/拓扑锁竞争、拓扑或串口缺失、停止帧发送失败、截止时间耗尽或 UART 排空超时而返回 `false`。初始化失败时调用方会拒绝
启动，但运行中/收尾路径当前主要记录错误，没有可靠重试/fallback、设备 ACK 或制动保证。停止操作重复发送 `MODE_STOP` 并有界
排空 UART；它不是持续以零增益命令覆盖队列，也不证明电机已经物理停止。

## 6. FSM 状态图和状态说明

```mermaid
stateDiagram-v2
    [*] --> PRONE_DISABLED
    PRONE_DISABLED --> STANDING_UP: LT+RT+Start / STAND_REQUEST\n执行器 gate 和健康检查通过
    PRONE_ENABLED --> STANDING_UP: STAND_REQUEST
    STANDING_UP --> STAND_HOLD: 插值完成
    STAND_HOLD --> RL_ACTIVE: LT+RT+LB / TOGGLE_RUN_REQUEST\n模型和 RL gate 已通过
    STANDING_UP --> RL_ACTIVE: LT+RT+LB / TOGGLE_RUN_REQUEST
    RL_ACTIVE --> FLIP_ACTIVE: LT+RT+LB / TOGGLE_RUN_REQUEST\nFlip 模型和 RL gate 已通过
    FLIP_ACTIVE --> RL_ACTIVE: LT+RT+LB / TOGGLE_RUN_REQUEST\n仅准备态可切换
    FLIP_ACTIVE --> FLIP_ACTIVE: LT+RT+A / BACK_FLIP_REQUEST\n后空翻完成后保持准备态
    PRONE_DISABLED --> LYING_DOWN: LT+RT+RB / SIT_REQUEST
    STAND_HOLD --> LYING_DOWN: SIT_REQUEST
    RL_ACTIVE --> LYING_DOWN: SIT_REQUEST
    FLIP_ACTIVE --> LYING_DOWN: SIT_REQUEST\n动作运行时延后到动作结束
    LYING_DOWN --> PRONE_ENABLED: 插值完成
    PRONE_DISABLED --> PRONE_DISABLED: Back / Center
    PRONE_ENABLED --> PRONE_DISABLED: DISABLE / EMERGENCY_STOP
    STANDING_UP --> PRONE_DISABLED: DISABLE / EMERGENCY_STOP
    STAND_HOLD --> PRONE_DISABLED: DISABLE / EMERGENCY_STOP
    RL_ACTIVE --> PRONE_DISABLED: DISABLE / EMERGENCY_STOP
    FLIP_ACTIVE --> PRONE_DISABLED: DISABLE / EMERGENCY_STOP
    LYING_DOWN --> PRONE_DISABLED: DISABLE / EMERGENCY_STOP
    PRONE_ENABLED --> FAULT_STOP: HARDWARE_FAULT / 健康失败
    STANDING_UP --> FAULT_STOP: HARDWARE_FAULT / 健康失败
    STAND_HOLD --> FAULT_STOP: HARDWARE_FAULT / 健康失败
    RL_ACTIVE --> FAULT_STOP: HARDWARE_FAULT / 健康失败
    FLIP_ACTIVE --> FAULT_STOP: HARDWARE_FAULT / 健康失败
    LYING_DOWN --> FAULT_STOP: HARDWARE_FAULT / 健康失败
```

状态定义来自 [`fsm_types.h`](../src/quadruped_fsm/include/quadruped_fsm/fsm_types.h)；转换和输出副作用来自
[`control_state_machine.cpp`](../src/quadruped_fsm/src/control_state_machine.cpp)。

| 状态 | 运行语义 |
| --- | --- |
| `PRONE_DISABLED` | 参考项目的 `IDLE`；初始/失能状态，不持续发送普通目标，进入该状态时请求停止并清空命令/策略上下文。 |
| `PRONE_ENABLED` | 参考项目的 `SIT`；完成趴下插值后保持 `sit_angles`，使用 `sit_kp/sit_kd`。 |
| `STANDING_UP` | 从当前姿态向 `default_angles` 做有限时间插值，默认 3 s，使用站立增益。 |
| `STAND_HOLD` | 参考项目的 `STAND`；站立目标保持在 `default_angles`，只有合法的策略和 RL gate ready 时才接受 RUN 进入请求。 |
| `RL_ACTIVE` | 策略循环以 `rclcpp::WallRate` 50 Hz 为软目标更新目标，PD 循环以 `rclcpp::WallRate` 1000 Hz 为软目标发送目标；进入/离开 RL 会递增 generation 并重置历史。 |
| `FLIP_ACTIVE` | 复用的 FLIP 状态。无动作时是特技准备态，使用站立目标和普通保持控制；收到后空翻事件后由独立 Flip runner 以 50 Hz 推进 131 帧 Tracking。动作完成后仍回到该准备态，LB 再切换回 `RL_ACTIVE`。 |
| `LYING_DOWN` | 参考项目的 `SIT_TRANSITION`；从当前目标向 `sit_angles` 做有限时间插值，默认 3 s；完成后回到 `PRONE_ENABLED`。 |
| `FAULT_STOP` | 故障停止锁存状态；发出软件停止请求、清空上下文，不会被普通 Back/Center 按键悄悄恢复到 enabled 状态，需人工检查并重启进程/重新初始化。 |

当前 `JoystickInterpreter` 采用参考项目的模式语义：Center/Back 停止，LT+RT+Start 产生
`STAND_REQUEST`，LT+RT+RB 产生 `SIT_REQUEST`，LT+RT+LB 通过锁存产生
`TOGGLE_RUN_REQUEST`。Start/RB 是保持型命令，LB 在释放后才允许下一次切换；A/B/X/Y 产生方向事件，
但只有 FLIP 准备态中的 A 当前会启动后空翻；B/X/Y 保留为空操作桩。
实现见 [`joystick_interpreter.cpp`](../src/quadruped_fsm/src/joystick_interpreter.cpp) 和部署层的
`joystickSnapshot()`。

## 7. 策略观测、张量和动作契约

### 7.1 单帧 47 维布局

`ObservationBuilder` 的顺序是固定 wire contract，不做运行时重排。策略时间周期为 0.6 s；当命令幅值不超过
`moving_command_threshold=0.1` 时 phase 两维为零，否则写入 `sin/cos`。

| 索引（闭区间） | 维度 | 名称 | 内容 |
| --- | ---: | --- | --- |
| 0–2 | 3 | `base_ang_vel` | 基座角速度 `wx, wy, wz` |
| 3–5 | 3 | `projected_gravity` | IMU 四元数反旋转后的重力方向 |
| 6–8 | 3 | `command` | `vel_x, vel_y, ang`，来自有效手柄或 `/cmd_vel` |
| 9–10 | 2 | `phase` | 运动命令有效时的 `sin(phase), cos(phase)`，否则 `[0, 0]` |
| 11–22 | 12 | `joint_pos_relative` | 当前 URDF 关节位置减 `default_angles`，顺序见下表 |
| 23–34 | 12 | `joint_vel` | 12 个关节速度 |
| 35–46 | 12 | `last_action` | 上一次已接受的 12 维策略输出 |
| **合计** | **47** | | |

实现见 [`policy_types.h`](../src/quadruped_policy/include/quadruped_policy/policy_types.h) 的常量和
[`observation_builder.cpp`](../src/quadruped_policy/src/observation_builder.cpp) 的显式偏移。输入必须为有限值；
构造失败或推理输出非有限时，部署节点请求硬件故障。

### 7.2 历史、输入输出名称和关节顺序

- 一帧 `47` 维，固定堆叠 `6` 帧，因此输入为 `6 × 47 = 282` 个 `float32`。
- `ObservationHistory` 导出顺序是 **`frame_major_current_first`**，即当前帧、上一帧，直到最旧帧。
- RL 上下文刚建立时，第一帧会复制填满 6 个槽位，不使用零填充；FSM 离开/进入 RL 会清空历史。
- 当前目标 RKNN/ONNX 契约的输入：名称 `obs_history`，形状 `[1, 282]`，类型 `float32`。
- 当前目标 RKNN/ONNX 契约的输出：名称 `actions`，形状 `[1, 12]`，类型 `float32`。
- 关节顺序固定为：`FL(hip, thigh, calf)`、`FR(hip, thigh, calf)`、`RL(hip, thigh, calf)`、`RR(hip, thigh, calf)`。

[`rknn_policy_runner.cpp`](../src/quadruped_policy/src/rknn_policy_runner.cpp) 会把模型张量名称、类型和 shape
与所选 profile 比较；metadata 校验还要求模型哈希、单帧维度、历史长度/顺序、动作维度、
`joint_order` 与 `action_scale` 和 profile 一致。该静态合同检查仍不能替代 RK3588 运行时加载、
数值一致性和实测延迟验证。

当前 HIM 的 profile、metadata、原始 ONNX、兼容 ONNX 和 RKNN 位于
[`policy/himloco`](../policy/himloco)，launch 通过 `policy_root` 与 `policy_name` 解析
`config.yaml`、`policy.rknn` 和 `metadata.yaml`。兼容 ONNX 只做两处等价重写：把 `ReduceL2`
展开为 `Mul -> ReduceSum -> Sqrt`，并把观测裁剪 `Min(Max(x, lo), hi)` 化简为
`x - Max(x - hi, 0)`（原板端 librknnrt 1.6.0 无法 lowering `Min`；当前 2.3.2 沿用已验证转换图）。两者都不改变
输入输出合同或控制逻辑；主机侧转换通过不代表目标板 Runtime 已验证。
命令协议、反馈 mode、力矩限制和 watchdog 的执行器 gate，以及板端 RKNN 和 RL 控制增益 gate，
默认均为 `false`，因此当前默认行为是诊断态 fail closed。

### 7.3 Flip Tracking 69 维合同

Flip 不使用 `quadruped_policy` 的 47 维帧、6 帧历史或速度命令。独立运行器从
`policy/flip/backflip_reference.csv` 读取 131 帧参考数据，并以 `obs [1,69] -> actions [1,12]`
调用 `flip.rknn`。观测布局、参考帧时序、动作缩放和转换命令见
[Flip 策略部署说明](flip_policy_deployment.md) 与 [Flip 工具说明](../tools/flip_policy/README.md)。

Flip 的目标由 `q_default + action_scale * action` 得到，随后使用独立的 Flip 跟踪发送路径；该路径不复用
HIM 的动作历史，也不把参考 `joint_vel` 直接作为电机速度目标。参考 CSV 在运行器内加载，不能在控制循环中逐次读取文件。

### 7.4 HIM 12 维动作缩放和硬件映射

每条腿的动作缩放为 `[0.125, 0.5, 0.5]`，四腿重复（hip 为训练侧
`action_scale 0.5 × hip_reduction 0.25`）：

```text
action_scale = [0.125, 0.5, 0.5,
                0.125, 0.5, 0.5,
                0.125, 0.5, 0.5,
                0.125, 0.5, 0.5]
joint_target = default_angles + action * action_scale
```

`action=0` 对应默认站立角 `[0, 0.9, -1.8] × 4`。随后 `RobotBackend::sendTargets()` 会：

1. 按 `joint_lower/joint_upper` 限制目标；
2. 将 URDF 目标转换为电气坐标 `(target - motor_zero_angles) × direction`；
3. 以当前电机速度计算阻尼/摩擦前馈；
4. 发送零速度、前馈力矩、Kp/Kd 的位置控制帧。

因此策略输出是**归一化风格的关节位置增量**，不是直接的 12 维电流/力矩命令，也没有在策略层接入跳跃或楼梯
动作服务。策略参数在 [`config.yaml`](../policy/himloco/config.yaml)，机械参数在
[`ri_4438_hardware.yaml`](../policy/ri_4438_hardware.yaml)，坐标换算在
[`robot_backend.cpp`](../src/quadruped_deploy/src/robot_backend.cpp)。

## 8. UART → CAN board → 4 CAN port → 12 motor 硬件链路

```mermaid
flowchart LR
    UART["/dev/ttyACM*\nUART 4 Mbps"] --> SER["lively_serial\nCRC8/CRC16 + recv thread"]
    SER --> BOARD["CANboard 1\nCAN-FD BRS"]
    BOARD --> P1["CANport 1\nFL: hip/thigh/calf"]
    BOARD --> P2["CANport 2\nFR: hip/thigh/calf"]
    BOARD --> P3["CANport 3\nRL: hip/thigh/calf"]
    BOARD --> P4["CANport 4\nRR: hip/thigh/calf"]
    P1 --> M1["3 x 4438_30"]
    P2 --> M2["3 x 4438_30"]
    P3 --> M3["3 x 4438_30"]
    P4 --> M4["3 x 4438_30"]
```

实际初始化顺序在 [`robot.cc`](../src/livelybot_serial/src/hardware/robot.cc) 中：

1. `robot` 从 ROS 参数读取波特率、`Serial_Type`、`CANboard_num` 和每个 port 的 `serial_id`；
2. 按 `Serial_Type` 枚举并校验支持的 CDC-ACM 控制器，再按显式 `serial_id` 建立拓扑；缺少前缀时校验稳定绑定，异常时 fail closed；
3. 创建 `canboard`，由每个 board 创建 `canport`，再将每个 port 的电机收集到稳定的 12 电机索引；
4. 每个 UART 启动 `recv_1for6_42` 接收线程，解析帧、CRC 并更新电机反馈；
5. 发送时由每个 `motor` 暂存 PD 参数，`canboard::motor_send_2()` 汇总到各 port，再由 UART 写出 CAN-FD 控制帧。

当前 YAML 的映射为：

| CAN port | 电机 1 | 电机 2 | 电机 3 |
| --- | --- | --- | --- |
| 1 | `FL_hip` | `FL_thigh` | `FL_calf` |
| 2 | `FR_hip` | `FR_thigh` | `FR_calf` |
| 3 | `RL_hip` | `RL_thigh` | `RL_calf` |
| 4 | `RR_hip` | `RR_thigh` | `RR_calf` |

硬件配置中的 `robot/motor_timeout_ms` 当前为 `0`，表示没有启用驱动侧通信 watchdog；部署节点的 `rclcpp::WallRate` 软目标 50 Hz
`feedbackHealthy()` 监控只能在软件层发现缓存反馈异常，不能替代驱动器内部通信 watchdog 或独立硬件保护。

读取和发送的部署边界由 [`robot_backend.h`](../src/quadruped_deploy/include/quadruped_deploy/robot_backend.h) 提供；
反馈通过 SDK 公共快照接口读取。停止路径使用有界
`stop_and_flush()` 重试停止帧并排空各 UART 输出队列；当前协议没有设备 ACK，因此这是可确认的
主机侧发送状态，不是电机物理停止证明。

## 9. 从构建到 launch 的流程和常用脚本

### 9.1 构建与启动顺序

1. **准备 ROS 2 环境**：安装原生 `/opt/ros/humble` 和 `python3-colcon-common-extensions`。
   可先执行 `./build.sh --dry-run` 查看构建命令。
2. **编译工作区**：`./build.sh` 加载 Humble 环境，在工程根目录运行
   `colcon build --cmake-args -DCMAKE_BUILD_TYPE=Release`；依赖缺失时直接报错。
   成功后执行 `source install/setup.bash`。
3. **准备硬件权限**：部署脚本读取 `policy/devices.yaml` 并尝试设置已配置设备的权限；也可手工检查设备存在、串口波特率和手柄节点。
4. **启动主链路**：`./scripts/deploy.sh` 加载环境并执行
   `ros2 launch quadruped_deploy deploy_ri_4438.launch.py`。脚本显式传入仓库根 `policy_root`；launch 加载
   [`devices.yaml`](../policy/devices.yaml)、[`ri_4438_hardware.yaml`](../policy/ri_4438_hardware.yaml)、
   [`joy.yaml`](../policy/joy.yaml)、[`safety.yaml`](../policy/safety.yaml) 和所选策略的 `config.yaml`。
5. **部署节点初始化**：创建 `RobotBackend`，检查 12 电机并先执行一次停止/排空；若 HIM 模型路径为空、文件不存在或张量契约不符，
   节点仍可保持非 RL 生命周期，但不会允许进入 `RL_ACTIVE`。若 Flip 模型或参考 CSV 不可用，则不会允许进入 `FLIP_ACTIVE`。
6. **策略准备**：HIM/RUN 模型按当前 47/6/12 契约执行 `tools/model_convert/convert_model.sh`；Flip 模型必须执行
   `tools/flip_policy/convert_flip_model.sh`。两套转换产物分别写入 `policy/himloco/` 和 `policy/flip/`，并在目标 ARM/RKNN 环境验证。

### 9.2 常用脚本

| 命令 | 作用 | 注意 |
| --- | --- | --- |
| `./build.sh` | 一键构建 ament/colcon 工作区 | 依赖原生 Humble 和 ament/colcon |
| `./scripts/build_humble.sh --dry-run` | 只打印构建命令 | 不执行编译、不修改文件 |
| `./scripts/deploy.sh` | 加锁并启动主部署 | 依赖 `install/setup.bash` 和 ROS 2 launch |
| `./scripts/stop.sh` | ROS kill 后等待清理，必要时发送 TERM | 超时后报错并保留进程，不使用 SIGKILL 绕过停止/排空 |
| `./scripts/feedback.sh` | 查询电机版本/反馈 | 使用 `feedback_ri_4438.launch.py`，不会替代实机安全检查 |
| `./scripts/set_zero.sh` | 将当前姿态写入电气零位 | 必须先摆到 `motor_zero_angles`，且不能有其他控制节点占用电机 |
| `./tools/model_convert/convert_model.sh --dry-run` | 打印 HIM/RUN PT/ONNX→RKNN 检查/转换命令 | RKNN Toolkit2 是外部依赖，运行时库不等于转换工具 |
| `./tools/flip_policy/convert_flip_model.sh --validate-only` | 验证 Flip ONNX、NPZ/CSV 和 action-only 图，不写 RKNN | 不使用 HIM/RUN 的 `[1,282]` 转换合同 |
| `./tools/flip_policy/convert_flip_model.sh --target rk3588 --force` | 生成 Flip `flip_action.onnx`、`flip.rknn` 和 metadata | 需匹配的主机 RKNN Toolkit2；仍需板端验证 |
| `python3 tools/motor_error_debug/record_motor_errors.py --duration 10` | 记录/绘制电机误差 | 输出写入 `tools/motor_error_debug/motor_error_logs/` |

## 10. 已实现范围与 actions 边界

### 10.1 当前代码已实现/可静态确认的范围

- ROS 2 主部署节点、`PRONE_DISABLED` 到 `RL_ACTIVE`/`FLIP_ACTIVE` 的生命周期 FSM，以及硬件故障停止路径；
- `rclcpp::WallRate` 软目标 1000 Hz 位置 PD、HIM/Flip 各自 `rclcpp::WallRate` 软目标 50 Hz 推理、`rclcpp::WallRate` 软目标 50 Hz 安全检查和
  `rclcpp::WallRate` 软目标 10 Hz 状态/目标发布；
- HIM 的 47 维单帧、6 帧 `frame_major_current_first` 历史、`[1,282]`→`[1,12]` 模型契约，以及 Flip 的 69 维单帧、131 帧参考和 `[1,69]`→`[1,12]` 模型契约；
- 12 电机方向/零位/限位、阻尼/摩擦前馈、UART/CAN-FD 拓扑和有界 stop-and-flush；
- Yesense IMU 驱动、手柄到 `sim2real_msg/Joy`/`cmd_vel` 的 ROS 接口，以及主机侧 FSM/策略/串口测试源码。

“已实现”表示源码和单元测试中存在对应逻辑，不表示目标机器人已上电运行或策略效果已验证。

### 10.2 动作与仿真边界

`RUN` 中 LT+RT+LB 进入 `FLIP` 准备态；仅在 `FLIP` 中 LT+RT+A 启动后空翻 Tracking。
动作完成后回到 `FLIP` 准备态，B/X/Y 当前不执行动作。旧 Stage_Wise 轨迹边界见
[历史说明](stage_wise_flips.md)，当前 Tracking 链路见 [Flip 部署说明](flip_policy_deployment.md)。
仓库不包含配套的训练/仿真环境；模型转换工具只负责格式和张量契约。

## 11. 已知风险与待确认项

以下项目来自当前源码静态检查，发布或实机前必须逐项确认：

### 11.1 当前代码的安全边界（不是安全认证）

- **电机健康判定不覆盖全部故障状态**：`RobotBackend::feedbackHealthy()` 主要检查反馈指针、位置/速度/力矩/时间戳的有限性、
  新鲜度、软件关节限位和速度阈值；当前路径检查已验证的反馈 mode、fault bit 和 SDK 限位标记，但温度、电流与物理使能状态仍未全面覆盖。
- **停止命令不是物理停机证明**：`MODE_STOP`、`stop_and_flush()` 和 UART output queue drain 只能说明停止帧已尝试发送、传输队列已在
  有界时间内排空；锁竞争、拓扑缺失、发送失败或排空超时都可能让 `stop_and_flush()` 返回 `false`。调用方除初始化失败时拒绝启动外，
  运行中/收尾路径当前主要记录错误，没有可靠重试/fallback、设备 ACK 或制动保证；这些动作也不确认驱动器已经执行、刹车/机械系统已停下
  或机器人不会继续运动。
- **软件停止不是物理急停**：Center 只触发非锁存的软件停止/失能事件；`FAULT_STOP` 是 FSM 的锁存故障状态，但它仍依赖软件进程和
  通信链路，恢复前必须进程重启并由人工检查。两者都不能替代独立硬件 E-stop。
- **停止脚本不等于停机确认**：[`scripts/stop.sh`](../scripts/stop.sh) 会向记录的 launch 进程发送 SIGINT，等待正常退出；超时报告失败。脚本不发送 SIGKILL 绕过 `DeployNode::stop()`、析构或有界停止/排空。若仍有残留进程，脚本返回失败；即使退出成功，
  当前协议没有 STOP ACK，也不能把脚本退出当作电机物理停机确认。
- **IMU 检查有限**：`onImu()` 会先把四元数归一化，再计算 `projected_gravity`；因此投影重力范数门限本身较弱，主要只检查数值 finite、
  新鲜度、角速度有限性和范数范围。它不是方向、倾角、线加速度、传感器状态或序列号的 plausibility 检查，不能证明四元数方向、安装方向、
  坐标系符号或传感器朝向与训练约定一致。启动阶段电机保护有 `startup_grace_sec`，在 grace 期间即使没有新反馈，健康值也可能暂时保持为真以允许初始化继续。
- **反馈读取可能陈旧**：`readJointState()` 读取 SDK 缓存的位置/速度，但该控制/使能读取路径本身不检查反馈时间戳；PD/策略可能消费陈旧反馈。
  时间戳新鲜度只在 `rclcpp::WallRate` 软目标 50 Hz 的 `feedbackHealthy()` 中检查，而启动 grace 期间该检查尚未生效，因此不能把 `readJointState()` 成功
  或短暂的健康原子值当作“刚收到新反馈”。
- **策略和动作保护有限**：策略 runner 和命令限制器会检查 finite、张量契约、动作幅值/斜率、目标斜率与软件关节位置；仍没有经过台架确认的
  力矩/电流/温度保护或独立 watchdog。硬件 YAML 中各电机的 `pos_limit_enable` 和 `tor_limit_enable` 默认关闭；软件
  `joint_lower/joint_upper` 不能代替驱动器内部保护。硬件 `motor_timeout_ms=0` 也表示驱动侧通信 watchdog 未启用，软件 50 Hz feedback
  监控不能补足该保护。
- **脚本外的串口访问**：部署、反馈、调零脚本共用文件锁；直接运行 ROS 2 launch 或其他程序不受该脚本锁约束。
  必须避免其他进程同时占用电机串口。
- **调度频率不是实时保证**：PD 1000 Hz、策略 50 Hz、安全 50 Hz、日志 10 Hz 均只是 `rclcpp::WallRate` 软目标；没有线程实时优先级、deadline watchdog
  或最坏情况延迟证据，不能据此推出控制周期、停止延迟或策略达到 50 Hz。

### 11.2 具体风险和待确认项

1. **模型文件/契约/性能需在目标板闭环**：`policy/himloco/` 和 `policy/flip/` 中的 profile、metadata、ONNX、参考 CSV 和 RKNN 必须来自各自同一导出/转换链，
   并分别验证 HIM 的 `[1,282]`、Flip 的 `[1,69]`、`float32`、输入输出名称和 50 Hz 软目标下的实测推理耗时。
2. **实机验收边界**：构建与无硬件测试记录见 [迁移说明](ros2_migration.md)；RKNN、串口权限、设备枚举、四路 CAN 接线、IMU 姿态约定都需在目标机确认。
3. **反馈 mode 尚未闭环**：部署与工具已改用 SDK 公共快照接口，相关旧编译阻断已解除；但固件可接受的反馈
   mode 值尚无协议记录和带动力台架证据，`feedback_mode_verified` 仍为 `false`，执行器 gate 因此保持关闭。
4. **手柄输入适配**：本包 rclpy 节点直接读取 evdev，运行依赖已声明；新增手柄布局仍须校准。
6. **UART/CAN 身份尚需实机核对**：当前配置通过四个 by-id 路径与 serial_id 绑定 FL/FR/RL/RR。
   迁移保留该映射，首次运行前仍需逐路核对实物。
7. **停止和健康阈值仍需标定**：当前 `motor_feedback_timeout=0.15 s`、IMU timeout=0.20 s、重力范数范围 0.80–1.20、关节/速度阈值来自配置/代码；
   电机 fault/mode、温度、电流未纳入健康判断，`readJointState()` 可能读取陈旧缓存，且 `startup_grace_sec` 会暂时延后电机保护。硬件
   `motor_timeout_ms=0` 未启用驱动侧通信 watchdog；这些软件检查不能替代针对机械结构和通信延迟的实测验证。
8. **策略归一化边界**：`ObservationBuilder` 不做训练时噪声/归一化/裁剪，注释约定由导出的 ONNX 图负责；需要确认训练导出图确实包含相同预处理，避免实车输入分布错配。
9. **配置契约**：运行合同以 `policy/`、ROS 2 launch 和当前 C++ 源码为准。
10. **调零/并行控制风险**：`set_zero.sh` 是改变电机电气零位的操作，必须在机械姿态、限位和其他控制进程均确认后执行；部署期间不得运行
    `feedback.sh` 或 `set_zero.sh`，调零后要用反馈工具在独占串口窗口复核 12 个电机。

## 12. 推荐阅读顺序

建议按“运行入口 → 契约 → 生命周期 → 硬件 → 运维”的顺序阅读：

1. [`ARCHITECTURE_CONTEXT.md`](../ARCHITECTURE_CONTEXT.md)：先看系统状态、接口契约和已知技术债；
2. [`README.md`](../README.md)：了解仓库布局、常用命令和目标设备背景；
3. [`src/quadruped_deploy/launch/deploy_ri_4438.launch.py`](../src/quadruped_deploy/launch/deploy_ri_4438.launch.py)、
   [`policy/registry.yaml`](../policy/registry.yaml)、[`policy/himloco/config.yaml`](../policy/himloco/config.yaml) 和
   [`policy/ri_4438_hardware.yaml`](../policy/ri_4438_hardware.yaml)：确认策略、参数、设备和启动顺序；
4. [`src/quadruped_deploy/src/quadruped_deploy_node.cpp`](../src/quadruped_deploy/src/quadruped_deploy_node.cpp)：阅读初始化、回调、FSM 应用和五条工作循环；
5. [`src/quadruped_fsm/include/quadruped_fsm/fsm_types.h`](../src/quadruped_fsm/include/quadruped_fsm/fsm_types.h) 与
   [`src/quadruped_fsm/src/control_state_machine.cpp`](../src/quadruped_fsm/src/control_state_machine.cpp)：确认状态、事件和故障优先级；
6. [`src/quadruped_policy/include/quadruped_policy/policy_types.h`](../src/quadruped_policy/include/quadruped_policy/policy_types.h)、
   [`observation_builder.cpp`](../src/quadruped_policy/src/observation_builder.cpp)、[`observation_history.cpp`](../src/quadruped_policy/src/observation_history.cpp)
   和 [`rknn_policy_runner.cpp`](../src/quadruped_policy/src/rknn_policy_runner.cpp)：确认 HIM 的 47/282/12 张量接口；再阅读
   [`src/quadruped_flip_policy/src/flip_rknn_policy_runner.cpp`](../src/quadruped_flip_policy/src/flip_rknn_policy_runner.cpp)：确认 Flip 的 69/12 接口；
7. [`src/quadruped_deploy/src/robot_backend.cpp`](../src/quadruped_deploy/src/robot_backend.cpp) →
   [`src/livelybot_serial/src/hardware/robot.cc`](../src/livelybot_serial/src/hardware/robot.cc) →
   [`src/livelybot_serial/src/hardware/canboard.cc`](../src/livelybot_serial/src/hardware/canboard.cc) →
   [`src/livelybot_serial/src/hardware/canport.cc`](../src/livelybot_serial/src/hardware/canport.cc) →
   [`src/livelybot_serial/src/hardware/motor.cc`](../src/livelybot_serial/src/hardware/motor.cc)：跟踪目标如何落到 UART/CAN 电机；
8. 最后阅读 [`scripts/`](../scripts/)、[`tools/model_convert/`](../tools/model_convert/)、测试目录和未接入的 [`actions/`](../actions/)；
   将测试/候选动作和当前生产运行时分开理解。

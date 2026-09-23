# Sim2Real 运行时诊断指南

本文档用于在 ROS1 Noetic 目标机上只读检查手柄输入、FSM 日志、电机反馈和 IMU 数据。文中的 `rostopic echo`、`rostopic hz`、`rostopic info`、`rosnode list` 等命令只读取 ROS 状态；按 `Ctrl+C` 结束持续输出。

> 当前检查环境只有 ROS2 Humble，没有 ROS1 Noetic 和本项目的 `devel` 工作空间，因此本文命令依据源码接口整理，未在当前主机上实际运行。应在已经完成 catkin 编译的 ROS1 Noetic 目标机上执行。

## 1. 环境准备

每个用于运行 ROS 命令的新终端都先加载环境：

```bash
export SIM2REAL_WS=/absolute/path/to/Sim2real_master
source /opt/ros/noetic/setup.bash
source "$SIM2REAL_WS/devel/setup.bash"
```

将 `SIM2REAL_WS` 替换为实际工作空间路径。

检查 ROS master 是否可用：

```bash
rosnode list
```

如果提示无法连接 master，并且当前没有其他终端运行 `roscore`，在一个独立终端中执行：

```bash
source /opt/ros/noetic/setup.bash
roscore
```

保持该终端运行。已有 master 时不要再启动第二个 `roscore`。

先查看当前节点和话题，有助于判断后续应该检查哪一层：

```bash
rosnode list
rostopic list
```

## 2. 快速命令索引

| 检查对象 | 一帧或当前状态 | 持续观察或频率 |
| --- | --- | --- |
| 原始手柄 | `rostopic echo -n 1 /joy` | `rostopic hz /joy` |
| 映射后手柄 | `rostopic echo -n 1 /joy_msg` | `rostopic hz /joy_msg` |
| 速度命令 | `rostopic echo -n 1 /cmd_vel` | `rostopic echo /cmd_vel` |
| FSM 和安全日志 | `rostopic echo -n 1 /rosout` | 见 [第 4 节](#4-fsm-状态与安全日志)的过滤命令 |
| 关节反馈 | `rostopic echo -n 1 /qd_motor_state` | `rostopic hz /qd_motor_state` |
| 关节目标 | `rostopic echo -n 1 /qd_motor_target` | `rostopic hz /qd_motor_target` |
| 底层电机反馈 | `rostopic echo -n 1 /error_joint_states` | `rostopic hz /error_joint_states` |
| 变换后 IMU | `rostopic echo -n 1 /imu/data` | `rostopic hz /imu/data` |
| 厂家原始 IMU | `rostopic echo -n 1 /imu/original_data` | `rostopic hz /imu/original_data` |

## 3. 手柄输入

### 3.1 检查设备和节点

先在 `policy/devices.yaml` 中把 `dev` 的
`/dev/input/by-id/CONFIGURE_GAMEPAD-joystick` 占位值替换为实机稳定路径，再确认软链接存在：

```bash
export JOY_DEVICE=/dev/input/by-id/REPLACE_WITH_REAL_GAMEPAD-joystick
ls -l "$JOY_DEVICE"
```

路径必须唯一指向当前手柄。只检查权限和路径即可；本文不建议通过 `sudo` 或 `chmod` 临时修改设备权限。

如果手柄节点尚未运行，可以单独启动手柄和映射节点。

> 仅在部署节点未运行的独立测试环境中执行下面的手柄启动及逐键测试；部署节点运行时，手柄映射是主动控制输入，以下 `echo`/`hz` 本身只读，但不要为了观察而逐个触发按钮或使能组合。

```bash
roslaunch quadruped_deploy joy_teleop.launch \
  policy_root:="$SIM2REAL_WS/policy" policy_name:=himloco
```

这个 launch 会启动 `joy_node` 和 `joy_teleop`，配置见 [joy_teleop.launch](../src/quadruped_deploy/launch/joy_teleop.launch)、[devices.yaml](../policy/devices.yaml) 与 [joy.yaml](../policy/joy.yaml)。如果已有节点占用同一个手柄设备，不要重复启动。

### 3.2 查看三层输入

查看驱动输出的原始轴和按钮数组：

```bash
rostopic echo /joy
```

`/joy` 的类型是 `sensor_msgs/Joy`，主要字段为 `axes[]` 和 `buttons[]`。按键或推动摇杆时，相应数组元素应发生变化。

查看映射后的具名字段：

```bash
rostopic echo /joy_msg
```

`/joy_msg` 的类型是 `sim2real_msg/Joy`，包含左右摇杆、扳机、十字键以及 A/B/X/Y、LB/RB 等字段。字段定义见 [Joy.msg](../src/sim2real_msg/msg/Joy.msg)。

查看映射后的速度命令：

```bash
rostopic echo /cmd_vel
```

`/cmd_vel` 的类型是 `geometry_msgs/Twist`。当前配置主要使用：

| 字段 | 含义 |
| --- | --- |
| `linear.x` | 前后速度命令 |
| `linear.y` | 左右速度命令 |
| `angular.z` | 偏航角速度命令 |

可分别查看话题频率：

```bash
rostopic hz /joy
rostopic hz /joy_msg
rostopic hz /cmd_vel
```

`joy_node` 当前配置了 20 Hz 自动重复；手柄静止时是否持续输出，还取决于节点配置和映射行为。

### 3.3 手柄无输出时

按以下顺序检查：

```bash
rostopic info /joy
rostopic info /joy_msg
rostopic info /cmd_vel
rosnode list
ls -l /dev/input/by-id/
```

- `/joy` 没有 publisher：检查 `joy_node` 是否启动、设备路径是否正确。
- `/joy` 有数据但 `/joy_msg` 没有：检查 `joy_teleop` 是否启动，以及工作空间消息是否已编译并加载。
- `/joy_msg` 正常但 `/cmd_vel` 不变化：检查 [joy.yaml](../policy/joy.yaml) 中的轴映射和实际手柄型号。

## 4. FSM 状态与安全日志

当前部署节点没有单独发布 `/fsm_state` 话题，也没有 FSM 状态 service 或 diagnostics 接口。状态只能从 ROS 日志中的 `[Deploy]`、`[FSM]` 和 `[Safety]` 标签观察。

只显示相关日志：

```bash
rostopic echo /rosout --filter "'[FSM]' in m.msg or '[Safety]' in m.msg or '[Deploy]' in m.msg"
```

典型启动日志格式：

```text
[Deploy] started in STATE; policy_ready=true|false
```

典型状态转换日志格式：

```text
[FSM] -> STATE (generation=N)
```

状态含义如下：

| 状态 | 含义 |
| --- | --- |
| `PRONE_DISABLED` (`IDLE`) | 初始/停止状态 |
| `PRONE_ENABLED` (`SIT`) | 趴下保持 |
| `STANDING_UP` (`STAND_TRANSITION`) | 正在执行站起插值 |
| `STAND_HOLD` (`STAND`) | 站立保持 |
| `RL_ACTIVE` (`RUN`) | 强化学习策略控制中 |
| `LYING_DOWN` (`SIT_TRANSITION`) | 正在执行趴下插值 |
| `FAULT_STOP` | 故障停止 |

FSM 日志在节点启动、状态变化或异常发生时才产生，并不是持续心跳。开始监听后没有新行，不能据此判断 FSM 没有运行；也不要为了制造状态日志而操作电机使能按钮。实现位置见 [quadruped_deploy_node.cpp](../src/quadruped_deploy/src/quadruped_deploy_node.cpp)。

如果需要确认发布日志的节点，可以先查看所有节点，再检查目标节点的订阅和发布关系：

```bash
rosnode list
rosnode info NODE_NAME
```

将 `NODE_NAME` 替换为 `rosnode list` 中的实际名称。

## 5. 电机状态

这些话题只有在部署节点已经运行并成功获得相应反馈时才有意义。主部署 launch 会初始化电机并发送帧，不应把它当作普通的只读观察命令启动。本节不提供电机使能或主动下发目标的命令。

### 5.1 部署层关节反馈

查看完整一帧：

```bash
rostopic echo -n 1 /qd_motor_state
```

持续查看位置或速度数组：

```bash
rostopic echo /qd_motor_state/position
rostopic echo /qd_motor_state/velocity
```

`/qd_motor_state` 是 `sensor_msgs/JointState`，当前发布内容为：

- `name`：`j0` 至 `j11`；
- `position`：12 个经过方向和零位换算的关节角；
- `velocity`：12 个经过关节方向换算的关节速度；
- `effort`：当前为空。

### 5.2 部署层关节目标

```bash
rostopic echo -n 1 /qd_motor_target
rostopic echo /qd_motor_target/position
```

`/qd_motor_target` 只填充 12 个 `position`。它表示部署节点当前准备发送的关节目标，不是实测关节位置，也没有填充关节名称、速度或力矩。

### 5.3 底层电机反馈

```bash
rostopic echo -n 1 /error_joint_states
rostopic echo /error_joint_states/position
rostopic echo /error_joint_states/velocity
rostopic echo /error_joint_states/effort
```

`/error_joint_states` 也是 `sensor_msgs/JointState`，名称来自底层电机配置，`position`、`velocity` 和 `effort` 分别包含底层位置、速度和反馈力矩。通信超时的电机可能出现位置 `-999`、速度和力矩为 `0`。

这组数据处于底层电机坐标；`/qd_motor_state` 处于换算后的关节坐标。两者不能不经过方向和零位关系就逐项直接比较。

### 5.4 检查监控话题频率

```bash
rostopic hz /qd_motor_state
rostopic hz /qd_motor_target
rostopic hz /error_joint_states
```

这些监控话题的软件发布目标约为 10 Hz。这里测到的频率不代表 1000 Hz PD 循环、50 Hz 策略推理频率或硬件总线实际控制频率，也不能单凭 `rostopic hz` 判断实时控制是否达标。发布实现见 [部署节点](../src/quadruped_deploy/src/quadruped_deploy_node.cpp) 和 [底层 Robot 实现](../src/livelybot_serial/src/hardware/robot.cc)。

## 6. IMU 数据

### 6.1 单独启动 IMU 节点

先检查串口是否存在：

```bash
ls -l /dev/ttyS7
```

确认 ROS master 已运行、没有其他进程占用同一串口、也没有另一个 Yesense 节点运行后，可单独启动：

```bash
rosrun yesense_imu yesense_imu_node \
  _yesense_port:=/dev/ttyS7 \
  _yesense_baudrate:=460800
```

如需显式展示当前支持的安装参数，可以在启动时写全默认值：

```bash
rosrun yesense_imu yesense_imu_node \
  _yesense_port:=/dev/ttyS7 \
  _yesense_baudrate:=460800 \
  _frame_id:=base_link \
  _imu_to_base_roll_deg:=90.0 \
  _imu_to_base_pitch_deg:=0.0 \
  _imu_to_base_yaw_deg:=0.0
```

这只是显式写出当前默认安装关系，不表示任何其他安装姿态都应使用该值。安装角必须与实物方向一致。

### 6.2 查看变换后的标准 IMU 消息

查看完整一帧，并确认 `header.frame_id` 为 `base_link`：

```bash
rostopic echo -n 1 /imu/data
rostopic echo -n 1 /imu/data/header
```

分别查看角速度、线加速度和姿态四元数：

```bash
rostopic echo /imu/data/angular_velocity
rostopic echo /imu/data/linear_acceleration
rostopic echo /imu/data/orientation
```

检查发布频率和话题类型：

```bash
rostopic hz /imu/data
rostopic type /imu/data
rosmsg show sensor_msgs/Imu
```

`/imu/data` 当前含义为：

| 字段 | 单位或格式 | 处理方式 |
| --- | --- | --- |
| `angular_velocity` | rad/s | 已从厂家 deg/s 转换，并变换到机体坐标 |
| `linear_acceleration` | m/s² | 已变换到机体坐标，未去除重力 |
| `orientation` | 四元数 `x y z w` | 已补偿 IMU 到机体的固定安装旋转 |

默认安装旋转为 RPY `(90°, 0°, 0°)`。对角速度和加速度向量，对应轴关系是：

```text
[base_x, base_y, base_z] = [imu_x, -imu_z, imu_y]
```

静止时可检查加速度模长是否大致接近重力加速度；具体各轴正负还取决于实物安装和传感器约定。进行轴向检查时，应确保电机未使能、机器人获得可靠支撑，再缓慢绕机体各轴转动并观察相应角速度方向。

### 6.3 查看厂家原始数据

```bash
rostopic echo -n 1 /imu/original_data
rostopic echo -n 1 /yesense/all_data
```

这两个话题保留厂家原始结构，其中陀螺仪为 deg/s、加速度为 m/s²，而且消息没有标准 `Header`。它们没有应用 `/imu/data` 中的安装坐标变换。因此不能把原始字段与 `/imu/data` 按相同坐标和相同单位直接逐列比较。

安装变换在 [yesense_driver.cpp](../src/yesense_imu/src/yesense_driver.cpp) 中执行。三个 `imu_to_base_*_deg` 参数在第一帧数据到达时缓存；节点运行后再执行 `rosparam set` 不会立即改变输出，需要使用正确参数重启节点。`Yesense.cfg` 控制传感器动态配置，不控制该固定安装旋转。

## 7. 通用排查

### 7.1 话题不存在或没有数据

```bash
rosnode list
rostopic list
rostopic info /TOPIC_NAME
rostopic type /TOPIC_NAME
rosnode info NODE_NAME
```

排查顺序：

1. `rosnode list` 是否能连接 master；
2. 对应节点是否存在；
3. `rostopic info` 是否显示 publisher；
4. publisher 是否连接到期望的设备；
5. 消息类型是否已在当前工作空间编译并正确加载。

将 `/TOPIC_NAME` 和 `NODE_NAME` 替换为实际名称。

### 7.2 常见现象

| 现象 | 优先检查 |
| --- | --- |
| `rostopic: command not found` | 是否加载 `/opt/ros/noetic/setup.bash` |
| 找不到项目消息或 launch | 是否加载本项目 `devel/setup.bash`，项目是否已成功 catkin 编译 |
| `Unable to communicate with master` | `roscore` 是否运行、`ROS_MASTER_URI` 是否正确 |
| 话题存在但没有消息 | `rostopic info` 中是否有 publisher，设备是否存在且未被重复占用 |
| `/joy` 不存在 | `joy_node`、`policy/devices.yaml` 中唯一的 `/dev/input/by-id` 路径和 `joy` 包 |
| `/joy_msg` 不存在 | `joy_teleop`、配置加载和 `sim2real_msg` 构建结果 |
| `/imu/data` 不存在 | Yesense 节点、串口路径和串口占用情况 |
| 电机监控话题不存在 | 部署节点是否已成功构建并运行、硬件后端是否初始化成功 |

### 7.3 当前仓库限制

当前电机串口按参考项目通过 `/dev/ttyACM*` 前缀发现并按 `serial_id` 建立拓扑，手柄仍使用
`/dev/input/by-id` 配置并在歧义时 fail closed。执行器所需的命令协议、反馈 mode、力矩上限和 watchdog gate，以及 RL 所需的
板端 RKNN 与控制增益 gate，默认均为 `false`。

当前 `policy/himloco` 已包含原始 ONNX、`policy_compatible.onnx`、RKNN 和 metadata；
主机侧合同与 simulator parity 已通过。当前主机也没有 ROS1 Noetic 环境，RK3588 板端加载、
50 Hz 推理、串口/CAN、STOP ACK、反馈 mode、力矩/watchdog、IMU 安装方向和零位仍需
实机验证。诊断时不得绕过这些 gate。

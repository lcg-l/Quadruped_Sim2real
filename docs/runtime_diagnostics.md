# Sim2Real 运行时诊断指南

本文档用于在 ROS 2 Humble 目标机上只读检查手柄输入、FSM 日志、电机反馈和 IMU 数据。文中的 `ros2 topic echo`、`ros2 topic hz`、`ros2 topic info`、`ros2 node list` 等命令只读取 ROS 状态；按 `Ctrl+C` 结束持续输出。

> 本分支使用 ROS 2 Humble；验证记录见 [迁移说明](ros2_migration.md)。硬件读数仍须在实机检查。

## 1. 环境准备

每个用于运行 ROS 命令的新终端都先加载环境：

```bash
export SIM2REAL_WS=/absolute/path/to/Sim2real_master
source /opt/ros/humble/setup.bash
source "$SIM2REAL_WS/install/setup.bash"
```

将 `SIM2REAL_WS` 替换为实际工作空间路径。

ROS 2 使用 DDS 发现，不需要 roscore。各终端必须加载同一工作区，并使用相同的
`ROS_DOMAIN_ID`；跨机通信还需要一致的 RMW 配置和可用网络。

先查看当前节点和话题，有助于判断后续应该检查哪一层：

```bash
ros2 node list
ros2 topic list
```

## 2. 快速命令索引

| 检查对象 | 一帧或当前状态 | 持续观察或频率 |
| --- | --- | --- |
| 原始手柄 | `ros2 topic echo --once /joy` | `ros2 topic hz /joy` |
| 映射后手柄 | `ros2 topic echo --once /joy_msg` | `ros2 topic hz /joy_msg` |
| 速度命令 | `ros2 topic echo --once /cmd_vel` | `ros2 topic echo /cmd_vel` |
| FSM 和安全日志 | `ros2 topic echo --once /rosout` | 见 [第 4 节](#4-fsm-状态与安全日志)的过滤命令 |
| 关节反馈 | `ros2 topic echo --once /qd_motor_state` | `ros2 topic hz /qd_motor_state` |
| 关节目标 | `ros2 topic echo --once /qd_motor_target` | `ros2 topic hz /qd_motor_target` |
| 底层电机反馈 | `ros2 topic echo --once /error_joint_states` | `ros2 topic hz /error_joint_states` |
| 变换后 IMU | `ros2 topic echo --once /imu/data` | `ros2 topic hz /imu/data` |
| 厂家原始 IMU | `ros2 topic echo --once /imu/original_data` | `ros2 topic hz /imu/original_data` |
| Flip 模型/参考文件 | `ls -lh policy/flip/flip.rknn policy/flip/backflip_reference.csv` | 见 [Flip 部署说明](flip_policy_deployment.md) |
| 观测日志 | `python3 tools/read_obs_log.py --list ~/sim2real_logs/obs` | 见 [第 8 节](#8-观测日志obs-log) |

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
ros2 launch quadruped_deploy joy_teleop.launch.py \
  policy_root:="$SIM2REAL_WS/policy" policy_name:=himloco
```

这个 launch 会启动读取 Linux evdev 的 `joy_teleop` 适配器，配置见 [joy_teleop.launch.py](../src/quadruped_deploy/launch/joy_teleop.launch.py)、[devices.yaml](../policy/devices.yaml) 与 [joy.yaml](../policy/joy.yaml)。如果已有节点占用同一个手柄设备，不要重复启动。

### 3.2 查看三层输入

查看驱动输出的原始轴和按钮数组：

```bash
ros2 topic echo /joy
```

`/joy` 的类型是 `sensor_msgs/msg/Joy`，主要字段为 `axes[]` 和 `buttons[]`。按键或推动摇杆时，相应数组元素应发生变化。

查看映射后的具名字段：

```bash
ros2 topic echo /joy_msg
```

`/joy_msg` 的类型是 `sim2real_msg/Joy`，包含左右摇杆、扳机、十字键以及 A/B/X/Y、LB/RB 等字段。字段定义见 [Joy.msg](../src/sim2real_msg/msg/Joy.msg)。

查看映射后的速度命令：

```bash
ros2 topic echo /cmd_vel
```

`/cmd_vel` 的类型是 `geometry_msgs/msg/Twist`。当前配置主要使用：

| 字段 | 含义 |
| --- | --- |
| `linear.x` | 前后速度命令 |
| `linear.y` | 左右速度命令 |
| `angular.z` | 偏航角速度命令 |

可分别查看话题频率：

```bash
ros2 topic hz /joy
ros2 topic hz /joy_msg
ros2 topic hz /cmd_vel
```

`joystick_adapter.py` 当前配置了 50 Hz 自动重复；手柄静止时是否持续输出，还取决于节点配置和映射行为。

### 3.3 手柄无输出时

按以下顺序检查：

```bash
ros2 topic info /joy
ros2 topic info /joy_msg
ros2 topic info /cmd_vel
ros2 node list
ls -l /dev/input/by-id/
```

- `/joy` 没有 publisher：检查 `joy_teleop` 是否启动、设备路径是否正确。
- `/joy` 有数据但 `/joy_msg` 没有：检查 `joy_teleop` 是否启动，以及工作空间消息是否已编译并加载。
- `/joy_msg` 正常但 `/cmd_vel` 不变化：检查 [joy.yaml](../policy/joy.yaml) 中的轴映射和实际手柄型号。

## 4. FSM 状态与安全日志

当前部署节点没有单独发布 `/fsm_state` 话题，也没有 FSM 状态 service 或 diagnostics 接口。状态只能从 ROS 日志中的 `[Deploy]`、`[FSM]` 和 `[Safety]` 标签观察。

只显示相关日志：

```bash
ros2 topic echo /rosout --filter "'[FSM]' in m.msg or '[Safety]' in m.msg or '[Deploy]' in m.msg"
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
| `FLIP_ACTIVE` (`FLIP`) | 特技准备态；动作运行时由 Flip Tracking 策略控制 |
| `LYING_DOWN` (`SIT_TRANSITION`) | 正在执行趴下插值 |
| `FAULT_STOP` | 故障停止 |

FSM 日志在节点启动、状态变化或异常发生时才产生，并不是持续心跳。开始监听后没有新行，不能据此判断 FSM 没有运行；也不要为了制造状态日志而操作电机使能按钮。实现位置见 [quadruped_deploy_node.cpp](../src/quadruped_deploy/src/quadruped_deploy_node.cpp)。

如果需要确认发布日志的节点，可以先查看所有节点，再检查目标节点的订阅和发布关系：

```bash
ros2 node list
ros2 node info NODE_NAME
```

将 `NODE_NAME` 替换为 `ros2 node list` 中的实际名称。

## 5. 电机状态

这些话题只有在部署节点已经运行并成功获得相应反馈时才有意义。主部署 launch 会初始化电机并发送帧，不应把它当作普通的只读观察命令启动。本节不提供电机使能或主动下发目标的命令。

### 5.1 部署层关节反馈

查看完整一帧：

```bash
ros2 topic echo --once /qd_motor_state
```

持续查看位置或速度数组：

```bash
ros2 topic echo /qd_motor_state --field position
ros2 topic echo /qd_motor_state --field velocity
```

`/qd_motor_state` 是 `sensor_msgs/msg/JointState`，当前发布内容为：

- `name`：`j0` 至 `j11`；
- `position`：12 个经过方向和零位换算的关节角；
- `velocity`：12 个经过关节方向换算的关节速度；
- `effort`：当前为空。

### 5.2 部署层关节目标

```bash
ros2 topic echo --once /qd_motor_target
ros2 topic echo /qd_motor_target --field position
```

`/qd_motor_target` 只填充 12 个 `position`。它表示部署节点当前准备发送的关节目标，不是实测关节位置，也没有填充关节名称、速度或力矩。

### 5.3 底层电机反馈

```bash
ros2 topic echo --once /error_joint_states
ros2 topic echo /error_joint_states --field position
ros2 topic echo /error_joint_states --field velocity
ros2 topic echo /error_joint_states --field effort
```

`/error_joint_states` 也是 `sensor_msgs/msg/JointState`，名称来自底层电机配置，`position`、`velocity` 和 `effort` 分别包含底层位置、速度和反馈力矩。通信超时的电机可能出现位置 `-999`、速度和力矩为 `0`。

这组数据处于底层电机坐标；`/qd_motor_state` 处于换算后的关节坐标。两者不能不经过方向和零位关系就逐项直接比较。

### 5.4 检查监控话题频率

```bash
ros2 topic hz /qd_motor_state
ros2 topic hz /qd_motor_target
ros2 topic hz /error_joint_states
```

这些监控话题的软件发布目标约为 10 Hz。这里测到的频率不代表 1000 Hz PD 循环、50 Hz 策略推理频率或硬件总线实际控制频率，也不能单凭 `ros2 topic hz` 判断实时控制是否达标。发布实现见 [部署节点](../src/quadruped_deploy/src/quadruped_deploy_node.cpp) 和 [底层 Robot 实现](../src/livelybot_serial/src/hardware/robot.cc)。

## 6. IMU 数据

### 6.1 单独启动 IMU 节点

先检查串口是否存在：

```bash
ls -l /dev/ttyS7
```

确认 ROS 2 环境已加载、没有其他进程占用同一串口、也没有另一个 Yesense 节点运行后，可单独启动：

```bash
ros2 run yesense_imu yesense_imu_node --ros-args \
  -p yesense_port:=/dev/ttyS7 \
  -p yesense_baudrate:=460800
```

如需显式展示当前支持的安装参数，可以在启动时写全默认值：

```bash
ros2 run yesense_imu yesense_imu_node --ros-args \
  -p yesense_port:=/dev/ttyS7 \
  -p yesense_baudrate:=460800 \
  -p frame_id:=base_link \
  -p imu_to_base_roll_deg:=90.0 \
  -p imu_to_base_pitch_deg:=0.0 \
  -p imu_to_base_yaw_deg:=0.0
```

这只是显式写出当前默认安装关系，不表示任何其他安装姿态都应使用该值。安装角必须与实物方向一致。

### 6.2 查看变换后的标准 IMU 消息

查看完整一帧，并确认 `header.frame_id` 为 `base_link`：

```bash
ros2 topic echo --once /imu/data
ros2 topic echo --once /imu/data --field header
```

分别查看角速度、线加速度和姿态四元数：

```bash
ros2 topic echo /imu/data --field angular_velocity
ros2 topic echo /imu/data --field linear_acceleration
ros2 topic echo /imu/data --field orientation
```

检查发布频率和话题类型：

```bash
ros2 topic hz /imu/data
ros2 topic type /imu/data
rosmsg show sensor_msgs/msg/Imu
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
ros2 topic echo --once /imu/original_data
ros2 topic echo --once /yesense/all_data
```

这两个话题保留厂家原始结构，其中陀螺仪为 deg/s、加速度为 m/s²，而且消息没有标准 `Header`。它们没有应用 `/imu/data` 中的安装坐标变换。因此不能把原始字段与 `/imu/data` 按相同坐标和相同单位直接逐列比较。

安装变换在 [yesense_driver.cpp](../src/yesense_imu/src/yesense_driver.cpp) 中执行。三个 `imu_to_base_*_deg` 参数在第一帧数据到达时缓存；节点运行后再执行 `ros2 param set` 会被只读参数约束拒绝；修改配置后重启节点。传感器设置仍通过驱动的 query/setting 话题完成。

## 7. 通用排查

### 7.1 话题不存在或没有数据

```bash
ros2 node list
ros2 topic list
ros2 topic info /TOPIC_NAME
ros2 topic type /TOPIC_NAME
ros2 node info NODE_NAME
```

排查顺序：

1. `ros2 node list` 是否使用相同 ROS_DOMAIN_ID 和网络发现设置；
2. 对应节点是否存在；
3. `ros2 topic info` 是否显示 publisher；
4. publisher 是否连接到期望的设备；
5. 消息类型是否已在当前工作空间编译并正确加载。

将 `/TOPIC_NAME` 和 `NODE_NAME` 替换为实际名称。

### 7.2 常见现象

| 现象 | 优先检查 |
| --- | --- |
| `ros2 topic: command not found` | 是否加载 `/opt/ros/humble/setup.bash` |
| 找不到项目消息或 launch | 是否加载本项目 `install/setup.bash`，项目是否已成功 ament/colcon 编译 |
| 节点或话题无法发现 | ROS_DOMAIN_ID 是否一致、网络与 DDS/RMW 配置是否匹配 |
| 话题存在但没有消息 | `ros2 topic info` 中是否有 publisher，设备是否存在且未被重复占用 |
| `/joy` 不存在 | `joy_teleop`、`policy/devices.yaml` 中的 dev 路径和 event 设备权限 |
| `/joy_msg` 不存在 | `joy_teleop`、配置加载和 `sim2real_msg` 构建结果 |
| `/imu/data` 不存在 | Yesense 节点、串口路径和串口占用情况 |
| 电机监控话题不存在 | 部署节点是否已成功构建并运行、硬件后端是否初始化成功 |

### 7.3 当前仓库限制

当前电机串口通过 devices.yaml 的 by-id 路径和 `serial_id` 建立拓扑，手柄可使用
`/dev/input/by-id` 配置并在歧义时 fail closed。执行器所需的命令协议、反馈 mode、力矩上限和 watchdog gate，以及 RL 所需的
板端 RKNN 与控制增益 gate，默认均为 `false`。

当前 `policy/himloco` 已包含原始 ONNX、`policy_compatible.onnx`、RKNN 和 metadata；
`policy/flip` 已包含后空翻 action-only ONNX、RKNN、131 帧参考 CSV 和 metadata。
两套模型的主机侧合同与 simulator parity 已通过。RK3588 板端加载、
50 Hz 推理、串口/CAN、STOP ACK、反馈 mode、力矩/watchdog、IMU 安装方向和零位仍需
实机验证。诊断时不得绕过这些 gate。

Flip 相关启动日志重点检查：

```text
[Flip] tracking policy loaded from .../policy/flip/flip.rknn
[Flip] starting BACK
[FSM] -> FLIP (generation=N)
```

如果出现 `tracking policy is unavailable`、`Flip request ignored` 或
`direction is reserved for a future implementation`，分别表示 Flip 工件未加载、进入条件不满足，
或 B/X/Y 方向仍未实现。A 必须先在 `RUN` 中用 LB 进入 `FLIP` 准备态，再按 LT+RT+A；在 `RUN` 直接按 A 不会启动新后空翻。

动作完成后应看到 Flip 状态仍为 `FLIP`，而不是自动返回 `RUN`。再次按 LT+RT+LB 才返回行走策略。
动作期间按键切换会被忽略，Back/Center、硬件故障和安全超时仍有优先级。


## 8. 观测日志（obs log）

部署节点在每次运行时默认把策略每一步实际使用的观测落盘，用于事后对比仿真与实机、
以及复现限幅和推理异常。日志不需要话题、`rosbag` 或额外节点，节点启动时即创建。

### 8.1 找到本次运行的日志

日志根目录由 `obs_logging/save_path` 指定，默认 `$HOME/sim2real_logs`，文件写在
其 `obs/` 子目录，命名沿用旧栈习惯：

```
~/sim2real_logs/obs/<策略名>-<年-月-日-时-分-秒>.obslog
```

列出并浏览所有会话：

```bash
python3 tools/read_obs_log.py --list ~/sim2real_logs/obs
python3 tools/read_obs_log.py ~/sim2real_logs/obs/himloco-2026-09-24-18-22-10.obslog
```

只记录 `RL_ACTIVE` 期间的步骤，每次进入 RUN 都从新的一帧开始，并在单条记录里带上
FSM generation，因此一次运行中的多次 RUN 可以被分开。

### 8.2 每条记录包含什么

| 字段 | 说明 |
| --- | --- |
| `policy_input` | 282 维历史观测，与送进网络的张量逐元素一致（6 帧 × 47 维，按 metadata 的 `history_order` 排列） |
| `raw_action` | 网络原始输出，12 维 |
| `limited_action` | 经过命令限幅后的动作，12 维；与 `raw_action` 不一致即为限幅介入 |
| `joint_target` | 本步下发到 PD 的关节目标，12 维 |
| `policy_time` | 组帧使用的共同参考时刻相对本次 RUN 起点的时间，即 gait phase 的输入 |
| `monotonic_time` | 使用该观测时的主机单调时钟 |
| `inference_ms` | 本步推理耗时 |
| `generation` / `fsm_state` | 策略代次与当步 FSM 状态 |

文件头同时写入策略来源，便于确认日志对应哪个模型：`policy_name`、`policy.rknn` 的
`model_sha256`、`config.yaml` 与 `metadata.yaml` 路径、`history_order`、`action_scale`
和 `default_joint_position`。用它可以直接核对日志与 `policy/` 下当前工件是否同源。

导出为 `npz` 以便与训练侧数据对比：

```bash
python3 tools/read_obs_log.py <log> --npz /tmp/run.npz
```

`tools/obslog_harness.cpp` 用生产同源的 `ObsRecorder` 生成一份已知内容的日志，
可在不接硬件的情况下验证写入端与 `read_obs_log.py` 的格式合同。

### 8.3 写入行为与代价

`record()` 只把定长记录拷进环形缓冲，不做任何文件系统调用；真正的写入由独立线程
批量执行，且不在控制回路里 `fsync`。队列满时丢弃并计数，而不是阻塞 50 Hz 回路。
默认写入速率约 65 KB/s（50 Hz × 1320 B），跑一小时约 230 MB。

单文件超过 `obs_logging/max_storage_gb` 的一半（下限 32 MB）时滚动到
`*.partNN.obslog`；`obs/` 目录总量超过该预算时按修改时间删除最旧的会话。

正常退出（`Ctrl-C`／`ros2 launch` 关闭）会写入 footer，其中含记录数、丢弃数和写失败数。
被 `SIGKILL` 杀掉时没有 footer，`read_obs_log.py` 会提示并只恢复完整记录，不会报错。

写入端在落盘前检查记录序号严格递增：记录器自己分配序号，所以任何序号不递增的记录
（典型是被排空并清零、却仍被刷盘的环形槽）都会被拒绝写入而不是当成真实数据，
拒绝次数计入 `obslog_integrity_rejected`。读取端做同样的检查并丢弃这类记录，
因此硬杀之后的日志里不会混入全零的假记录。

### 8.4 关闭与确认没有拖慢控制

不需要日志时用 launch 参数关闭，参数透传同样支持：

```bash
ros2 launch quadruped_deploy deploy_ri_4438.launch.py obs_logging_enabled:=false
# 或
./scripts/deploy.sh obs_logging_save_path:=/data/sim2real_logs
```

是否拖慢控制看 `[Timing]` 里的 `obslog_*` 字段：`obslog_max_enqueue_us` 应远小于
20 ms 周期，`obslog_depth` 应长期贴近 0，`obslog_dropped` 和 `obslog_errors` 应保持
为 0。任一异常都只影响日志完整性，不会改变下发到电机的目标。


## RL 策略实际使用的反馈时序

RL 运行期间，部署节点每秒输出一条 `[Timing]` 日志，可在节点终端或 `/rosout` 中查看。
策略使用关节和 IMU 的短历史，以各路最新接收时间的最小值作为共同参考时刻，
在该时刻对关节角、关节速度、角速度和重力方向做插值，重力方向重新归一化。
每路数据必须有该时刻的样本或包围该时刻的两个样本，不做外推。
phase 使用共同参考时刻相对本次 RUN 第一帧的时间；command 和 last_action 保持策略步语义。
没有更新的共同参考时刻或缺少插值数据时，跳过推理和 history 更新，暂时保持上次目标；
连续无法组帧超过电机和 IMU 原有超时配置的较小值（默认 150 ms）时进入故障停止。
单个插值源样本的年龄也不能超过该值。

统计保留了插值源样本的原始接收时间，年龄使用主机单调时钟；它表示接收后的缓存年龄，
不包含电机内部采样到主机接收之前的未知延迟。`qd_motor_state` 的 10 Hz 发布时间不能代替这个年龄。

| 日志字段 | 含义 |
| --- | --- |
| `samples` | 本统计窗口完成的 RL 推理次数 |
| `max_feedback_age_ms` / `oldest_joint` | 各关节插值右端点的最大接收年龄及关节索引（FL、FR、RL、RR，每腿 hip、thigh、calf） |
| `max_feedback_span_ms` | 单帧各关节插值右端点接收时间跨度的窗口最大值，不是对齐后的时间差 |
| `repeated_joint_samples` | 相邻推理使用同一电机插值右端点序号的次数／可比较次数；同一端点可能支撑不同参考时刻，相同角度的新反馈不算重复 |
| `missing_joint_samples` | 尚未收到实际反馈或接收时间无效的关节样本数 |
| `max_imu_age_ms` | IMU 插值右端点的最大接收年龄 |
| `max_policy_period_ms` | 相邻已完成策略迭代开始时间的最大间隔；名义周期为 20 ms |
| `max_inference_ms` | 窗口内策略推理耗时最大值 |
| `max_sync_age_ms` | 使用观测时，共同参考时刻的最大年龄 |
| `max_sync_source_age_ms` | 所有关节和 IMU 插值源样本（包含左端点）的最大接收年龄 |
| `max_sync_bracket_ms` | 插值两个端点之间最大时间间隔；精确命中样本时为 0 |
| `sync_skips` | 本次 RUN 因没有新同步帧而跳过推理的累计次数 |
| `polls_sent/busy/failed` | 节点启动以来查询发送成功／锁忙跳过／不可用、协议不支持或传输失败的累计次数 |
| `obslog_written/dropped` | 观测日志已落盘／因队列满被丢弃的记录条数；`dropped` 持续增长说明日志拖慢或磁盘异常 |
| `obslog_depth` | 当前仍在等待写线程的记录条数；正常应接近 0，长期不回落说明写线程跟不上 |
| `obslog_max_enqueue_us` | `record()` 的最坏单次耗时（微秒），包含取锁和拷贝；它直接占用策略周期预算 |
| `obslog_errors` | 观测日志 `write()` 失败次数；非零时记录器已自动停写，控制回路不受影响 |
| `obslog_integrity_rejected` | 因序号不递增而被写入端拒绝的记录数；正常情况下恒为 0，非零说明有环形槽未被真实写入就被刷盘 |

接收序号只在电机反馈解码后递增，普通缓存读取不会递增；它与位置、速度、接收时间
在同一把锁内读取。拓扑重连会重置电机序号，比较时通过拓扑版本区分，避免把新对象当成旧帧。
策略调度仍为 50 Hz，查询仍为 50 Hz，history 仍为六帧；同步等待可能使实际推理次数减少。
同步只基于主机接收时间，并不代表电机和 IMU 在硬件上同时采样，也不能消除传输之前的延迟。

### Flip Tracking 反馈时序

Flip 同样以 50 Hz 为软目标，但不使用 HIM 的六帧 history。每次动作步从同步后的关节位置/速度、IMU 角速度和实际姿态构造
69 维输入，并从 CSV 取当前参考帧；参考帧与推理调用在 `quadruped_flip_policy` 内按 131 帧顺序推进。
参考 `joint_vel` 只进入观测，不直接作为电机速度目标；上一动作保存为网络原始输出。动作完成后 runner 返回 `finished=true`，
部署节点通知 FSM 清除动作运行标志并回到 FLIP 准备态。

Flip 的 `flipLoop()` 不在超时情况下推进参考帧。同步数据超过电机/IMU 超时、推理失败或代次发生变化时，旧动作不会继续写入目标，
并按现有故障路径处理。`qd_motor_target` 只反映当前目标，不能单独证明模型推理或动作成功。

查询的 `sent` 只说明所有相关端口的查询帧写入成功，不表示已经收到反馈。
不支持只读查询的旧协议会返回 `unsupported`，不再回退为零速度控制命令。

控制命令现在以完整批次在 SDK 内提交，查询使用独立局部帧；发送失败仍进入已有的故障停机路径。
多个串口实际依次写入，不能把这一事务解释为硬件同时执行，也不保证串口异常时能在 1 ms 内完成。
附加 `joint_frictionloss` 已设为零，PD 的 Kp、Kd 保持不变；以后如重新启用附加力矩，
后端会在发送前将关节坐标下的力矩转换到电机坐标。固件总力矩上限不属于这次变更。

## 可选误差记录工具

`tools/motor_error_debug/record_motor_errors.py` 已迁移到 rclpy 与 ROS 2 message_filters。
如需 CSV 和绘图，额外安装 `ros-humble-message-filters` 与 `python3-matplotlib`，
source 工作区后运行该脚本的 `--help` 查看参数。

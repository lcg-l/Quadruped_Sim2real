# 运行时诊断

## 1. 环境

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 node list
ros2 topic list
```

跨终端或跨主机检查时确认使用相同的 ROS 发行版、`ROS_DOMAIN_ID` 和 DDS 配置。

## 2. 快速检查表

| 对象 | 单次检查 | 持续检查 |
| --- | --- | --- |
| 原始手柄 | `ros2 topic echo --once /joy` | `ros2 topic hz /joy` |
| 映射手柄 | `ros2 topic echo --once /joy_msg` | `ros2 topic hz /joy_msg` |
| 速度命令 | `ros2 topic echo --once /cmd_vel` | `ros2 topic hz /cmd_vel` |
| 电机反馈 | `ros2 topic echo --once /qd_motor_state` | `ros2 topic hz /qd_motor_state` |
| 电机目标 | `ros2 topic echo --once /qd_motor_target` | `ros2 topic hz /qd_motor_target` |
| IMU | `ros2 topic echo --once /imu/data` | `ros2 topic hz /imu/data` |
| 节点日志 | `ros2 topic echo --once /rosout` | `ros2 topic echo /rosout` |

话题实际名称和类型以当前节点输出为准；诊断命令只读，不要为了观察而触发模式组合键。

## 3. 手柄

确认 `config/joy.yaml` 中的 `dev` 存在：

```bash
ls -l /dev/input/js0
ros2 topic echo --once /joy
ros2 topic echo --once /joy_msg
```

原始 `/joy` 应有轴和按钮变化，`/joy_msg` 应有具名字段变化。若没有输出，检查设备占用、权限、节点是否启动以及 XInput 映射是否匹配。

## 4. IMU 和电机反馈

先检查节点：

```bash
ros2 node list
ros2 topic echo --once /imu/data
ros2 topic echo --once /qd_motor_state
```

IMU 应有稳定时间戳、四元数和角速度；电机反馈应覆盖 12 个关节且名称、方向和数值合理。反馈超时、数值突变或腿部身份错误时停止继续操作。

也可以使用只读反馈脚本：

```bash
./scripts/moter_feedback.sh
```

## 5. 启动失败排查

按顺序检查：

1. `install/setup.bash` 是否来自当前工作区。
2. `ROS_DISTRO` 是否为 `humble`。
3. `SIM2REAL_ROBOT_NAME` 是否对应 `robot/` 下包含 `hardware/config.yaml` 的型号目录。
4. `config/` 与机器人目录是否完整。
5. 四路串口、IMU 和手柄设备是否存在且可访问。
6. locomotion/Flip 模型路径、配置文件名和张量形状是否一致。
7. RKNN 后端是否在正确架构上编译，板端驱动是否存在。

模型或 runner 初始化失败时，系统应保持在非 RL 状态；不要通过跳过检查强行进入带动力运行。

## 6. FSM 与安全日志

状态定义、按键优先级和故障路径见 [FSM 状态机逻辑](fsm.md)。观察部署终端中的状态切换、gate、反馈超时和停止原因。发生故障后，先执行：

```bash
./scripts/stop.sh
```

然后确认进程退出、设备状态和物理急停。`stop.sh` 当前无法获得硬件停止 ACK。

## 7. RL/FLIP 后端与周期诊断

部署策略按平台和是否使用视觉分配后端：

```text
RK3588: locomotion、姿态策略和 FLIP 使用 RKNN/NPU
Orin:   无视觉 locomotion、姿态策略和 FLIP 使用 ONNX/CPU
Orin:   D435i 视觉 locomotion 使用 ONNX Runtime CUDA/GPU
```

IMU 始终由独立的 Yesense 节点发布。若 RL 行走抖动，先检查部署日志中的
`[Timing]` 行：locomotion 默认 `50 Hz`，每周期约 `20 ms`。重点比较：

- `max_inference_ms`：RL 单次推理最大耗时；接近或超过 `20 ms` 表示可能无法稳定跟上周期。
- `max_policy_period_ms`：RL 实际两次策略更新的最大间隔；明显超过 `20 ms` 表示发生周期延迟。
- `max_imu_age_ms`：RL 使用的 IMU 数据年龄；升高表示策略使用了较旧的传感器样本。
- `repeated_joint_samples`、`missing_joint_samples`：电机反馈是否重复或缺失。

同时执行以下只读检查，区分 IMU 发布问题和策略线程负载问题：

```bash
ros2 topic hz /imu/data
ros2 topic hz /qd_motor_state
```

Orin 视觉模式的启动日志必须包含 `[Vision] policy loaded on ONNX CUDA GPU`。若提示
`CUDAExecutionProvider is unavailable`，应修复 GPU 版 ONNX Runtime、CUDA 或 cuDNN，
不要允许整个视觉策略静默回退为纯 CPU。ONNX Runtime 将少量形状或辅助节点分配给
CPU EP 属于正常的混合执行，不代表 CUDA provider 未加载。

FLIP 在 RK3588 使用独立 RKNN 和参考 CSV，在 Orin 使用 ONNX 内嵌参考输出。FLIP 失败时应另外确认启动日志中的
`[Flip] available tracking policies loaded`，并检查 `~/sim2real_logs/flip-*.csv` 中的
`inference_ms` 和帧间 `monotonic_time`。这可以区分 Flip 推理、参考轨迹或 IMU/反馈
连续性问题。

## 8. 观测日志

部署节点默认将策略输入、原始动作、限幅后动作、目标关节、推理耗时、FSM 状态和模型来源信息写入用户目录下的 `~/sim2real_logs/obs`。日志写入使用独立线程和有限队列，队列满时可能丢弃记录，不应被视为实时控制反馈。

调试工具位于 `tools/debug/`：

```bash
python3 tools/debug/read_obs_log.py --help
```

分析日志时同时记录主控平台、机器人型号、策略配置、模型文件哈希和运行库版本。

## 9. 停止超时

检查部署 PID 文件和进程：

```bash
cat .runtime/deploy.pid
ps -fp "$(cat .runtime/deploy.pid)"
```

可以通过 `STOP_ROS_GRACE_SECONDS` 调整等待时间。停止超时应转入人工急停和现场检查，不要直接忽略错误。

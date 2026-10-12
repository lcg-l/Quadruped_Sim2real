# Ubuntu 22.04 / ROS 2 Humble 迁移

分支：`mjlab-ros2`；基于 `mjlab` 的 `e40435c`。迁移日期：2026-10-12。

## 构建与运行

本分支使用 C++17、ament_cmake、colcon、rclcpp/rclpy 和 rosidl。
安装依赖与首启步骤见根目录 [README](../README.md)。无需 roscore 或 ROS 1 bridge。

```bash
source /opt/ros/humble/setup.bash
rosdep install --from-paths src --ignore-src --rosdistro humble -r -y
./build.sh --test
source install/setup.bash
ros2 launch quadruped_deploy deploy_ri_4438.launch.py --show-args
./scripts/feedback.sh --once
./scripts/deploy.sh
./scripts/stop.sh
```

`--show-args` 不访问硬件；后三个脚本需要正确配置的机器人设备。
脚本使用共享文件锁，防止同一用户通过这些脚本并行启动部署、反馈和调零。
`stop.sh` 向该工作区记录的 launch 进程发送 SIGINT；直接运行 `ros2 launch` 时用原终端 Ctrl-C。
串口和 evdev 权限通过设备组/udev 配置，启动脚本不再自动修改设备权限。

构建安装目录为 `build/`、`install/`、`log/`。不要复用旧分支的 catkin 缓存。
RK3588 ARM64 默认启用 RKNN；x86_64 默认关闭，不能在该主机上运行 RKNN 策略推理。
ARM 安装时将 `librknnrt.so` 一起安装到 `quadruped_policy/lib`，无需运行源码树中的库。

## 接口与参数变化

全部节点使用原生 ROS 2 消息与 QoS：IMU 发布/订阅使用 SensorDataQoS，手柄控制消息使用
Reliable/Volatile，`/joystick_mode` 使用 Transient Local 保留最新模式。
C++ 控制线程使用 WallRate；硬件反馈时间戳使用系统时钟，控制调度不依赖仿真 `/clock`。

现有 `policy/*.yaml`、模型、硬件方向、增益、FSM 和安全 gate 保持原始配置。
Python launch 将这些通用 YAML 展平为节点参数，例如 `robot/CANboard_num` 对应
`robot.CANboard_num`。SDK 的 robot/CAN board/CAN port/motor 共用所属进程的节点，
不存在全局参数服务器。启动配置是只读参数；修改后重启节点，避免运行中改变拓扑或安全门。

ROS 2 不支持结构体数组参数；`devices.yaml` 中原有 `Serial_Ports` 列表在 launch 中转换为
`robot.Serial_Ports.ids`、`.roles`、`.ports` 三个数组，SDK 验证数组长度、端口身份和唯一性。
直接使用 `ros2 run` 或 `livelybot_bringup` 的独立 launch 时，需提供标准 ROS 2
`/**: {ros__parameters: ...}` 参数文件，并使用上述三个数组。推荐使用
`quadruped_deploy/feedback_ri_4438.launch.py` 和 `set_zero_ri_4438.launch.py`，它们自动完成转换。

消息类型现在为 `包名/msg/类型名`，以下字段按 ROS 2 IDL 规则改名：

| 消息 | 原字段/类型 | ROS 2 字段/类型 |
| --- | --- | --- |
| sim2real_msg/Joy | L、R | l、r |
| livelybot_msg/MotorCmd | Kp、Kd | kp、kd |
| livelybot_msg/HighState | motorState | motor_state |
| livelybot_msg/LowCmd | motorCmd | motor_cmd |
| livelybot_msg/test | test | Test |
| YesenseImuAllData / YesenseImuSensorData | eulerAngle | euler_angle |
| YesenseIMUSetting | class | command_class |

手柄旧校准 JSON 的 L/R 字段在读取时自动映射为 l/r；实体按键行为不变。
移除了未接入运行代码的 dynamic_reconfigure 生成配置和无效 robot_node 示例。
Yesense query/setting 话题仍可使用，示例已更新为 `ros2 topic pub --once`。
IMU 可视化改用 RViz2；不再引用缺失的 ROS 1 教程插件。

## 验证方式与边界

本次在官方 `ros:humble-ros-base-jammy` 文件系统的隔离用户命名空间中实际验证：

- Ubuntu 22.04 / ROS 2 Humble：10 个包全部编译成功。
- `colcon test-result`：166 条测试结果，0 errors、0 failures、0 skipped（含 CTest 汇总项）。
- 安装空间中 8 个 launch 均可解析；反馈 launch 可加载共享 YAML，并在虚拟的缺失设备路径下拒绝启动。
- 本机 Ubuntu 24.04 / Jazzy 完成过辅助编译；本分支的部署目标和脚本默认环境仍为 Humble。

仓库提供 [Humble 容器构建](../docker/Dockerfile.humble) 和
[GitHub Actions](../.github/workflows/ros2-humble.yml)。测试覆盖：

- policy 观测、历史、golden 向量与模型契约；FSM、空翻轨迹、命令限幅、观测同步、日志与安全监视。
- 电机值快照并发、停止命令、PTY 串口传输、设备配置校验。
- 节点参数隔离、数值类型转换、只读约束、共享 YAML 的关节/端口配置与安全门保持。
- 真实 DDS 消息链路：向虚拟串口输入 Yesense 协议帧，检查 IMU 安装旋转和自定义消息；
  用合成输入驱动生产手柄发布器，验证小写消息字段与 QoS。
- 设备不存在时部署节点拒绝启动；IMU 串口等待及正常收数两种状态均可通过 SIGINT 退出。

测试不会连接或驱动机器人。RK3588 上的 RKNN 加载/性能、实际 UART/CAN、电机启停、
手柄热插拔和带动力动作仍须在目标板验证；原有 gate 不会因软件测试通过而开启。

迁移参考：[ROS 2 官方 C++ 迁移指南](https://github.com/ros2/ros2_documentation/blob/humble/source/How-To-Guides/Migrating-from-ROS1/Migrating-CPP-Packages.rst)、
[ROS 2 官方参数迁移说明](https://github.com/ros2/ros2_documentation/blob/humble/source/How-To-Guides/Migrating-from-ROS1/Migrating-Parameters.rst)。

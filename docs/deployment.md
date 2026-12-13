# 主控板部署

## 1. 适用环境

当前部署目标为 Ubuntu 22.04、ROS 2 Humble、RK3588/aarch64 主控板和对应 RKNPU2 驱动。开发机可以用于构建、模型检查和无动力测试，但不能代替目标板验证。

## 2. 部署前准备

在主控板确认：

```bash
uname -m
printenv ROS_DISTRO
test -e /dev/ttyS7
ls -l /dev/serial/by-id/
```

然后同步当前工作区，安装 ROS 依赖，并在板端原生构建：

```bash
rosdep install --from-paths src --ignore-src --rosdistro humble -r -y
./scripts/build.sh
PYTHONPATH=src/quadruped_config:src/quadruped_ble \
  python3 -m pytest -q src/quadruped_config/test src/quadruped_ble/test
source install/setup.bash
```

不要只同步旧的 ROS 1 或旧 `policy/` 目录；当前模型和配置位于 `robot/<robot>/`。

## 3. 设备和模型检查

按以下顺序检查，任何一项失败都不要进入带动力运行：

1. 确认四路电机串口稳定路径和物理腿身份。
2. 确认手柄设备路径和按钮映射。
3. 单独启动 IMU 或部署 launch，检查 `/imu/data`。
4. 使用反馈脚本检查 12 个电机状态。
5. 检查 locomotion 与 Flip 的模型、配置和参考文件。
6. 在目标板确认 RKNN Runtime、驱动和模型加载。
7. 使用视觉策略时，确认 D435i 深度话题持续发布、画面方向与深度单位正确，并核对相机安装外参。

电机反馈检查：

```bash
./scripts/moter_feedback.sh
```

电机调零：

```bash
./scripts/moter_set_zero.sh
```

调零前必须完成机械姿态、关节方向和反馈身份核对。

## 4. 启动和操作

策略推理后端可在启动入口选择：

```bash
./scripts/deploy.sh npu   # 使用 policy.rknn
./scripts/deploy.sh cpu   # 使用 policy.onnx，由 ONNX Runtime CPU 推理
```

CPU 方式要求构建时启用工作区的 `onnx_runtime` ROS 包；后端不会在加载失败时静默切换到另一种方式。

### D435i 视觉策略自动选择

`deploy.launch.py` 默认使用 `vision_policy:=auto`：

- Linux USB 设备中检测到 Intel RealSense D435i 时，启动 `realsense2_camera`，将 locomotion/RL
  切换到 `robot/<robot>/policy/locomotion/vision/policy.onnx`，该模型独立使用 CPU ONNX Runtime；
- 未检测到 D435i 时，不启动相机节点，继续使用启动参数指定的现有盲走模型；
- 视觉模式下只有收到新鲜的 `/camera/camera/depth/image_rect_raw` 后才允许进入 TROT；运行中深度流
  超时会触发停止保护。

可显式覆盖自动选择：

```bash
./scripts/deploy.sh npu vision_policy:=off  # 即使连接相机也使用盲走模型
./scripts/deploy.sh cpu vision_policy:=on   # 要求相机和视觉模型必须可用
```

视觉模型按元数据要求使用两帧约 `100 ms` 间隔的平面深度，预处理为 `2 x 23 x 44`。当前模型的
名义相机外参是机身坐标前方 `0.174 m`、上方 `0.041 m`、下俯 `28°`；实机安装偏差应控制在训练
随机化范围内。视觉模式还要求安装 ROS 2 包 `realsense2_camera`。

启动命令中的 `cpu|npu` 仍控制起身、倒立等已有策略的后端，不会被视觉模型自动改写。

这里的后端选择只作用于 locomotion/SuperMimic 策略：

| 启动参数 | locomotion/RL | FLIP Tracking | IMU |
| --- | --- | --- | --- |
| `cpu` | `policy.onnx`，CPU/ONNX Runtime | 四方向 ONNX/CPU | 独立的 Yesense IMU 节点 |
| `npu` | `policy.rknn`，NPU/RKNN | 四方向 ONNX/CPU | 独立的 Yesense IMU 节点 |

因此，`./scripts/deploy.sh cpu` 不会把 FLIP 或 IMU 切换到 CPU。当前 FLIP 仍要求
`quadruped_flip_policy` 编译并启用 RKNN；CPU ONNX 后端只替代 locomotion/RL 的推理。
locomotion 和 FLIP 使用独立线程和独立策略状态，不能用 RL 的加载结果推断 FLIP 是否可用。

locomotion 和 FLIP 默认均为 `50 Hz`。CPU 模式下每次 RL 推理需要在约 `20 ms` 周期内完成；
如果推理耗时超过该周期，可能造成 RL 实际周期变长、动作更新不均匀和行走抖动。该现象
不等同于 IMU 驱动本身切换或必然掉帧，应结合运行时 `[Timing]` 日志和 `/imu/data` 频率分别确认。

启动后初始状态为 `IDLE`。状态流程、手柄组合、正常停止和故障停机规则见
[FSM 状态机逻辑](fsm.md)。带动力运行前仍必须完成本文档后续的设备、模型和安全门槛检查。

## 5. 停止

优先使用：

```bash
./scripts/stop.sh
```

脚本向由 `deploy.sh` 记录的 launch 进程发送 `SIGINT`，等待控制器执行停止和线程退出。直接运行 `ros2 launch` 时使用原终端 `Ctrl-C`。停止协议当前没有硬件 ACK，软件退出不能证明电机已经物理断能。

## 6. 机器人型号选择

源码脚本默认使用 `ri_4530`。选择另一套已支持配置：

```bash
SIM2REAL_ROBOT_NAME=ri_5036 ./scripts/deploy.sh npu
```

型号专用硬件、软件、locomotion 和 Flip 文件必须成组使用。当前 launch 层只接受 `ri_4530` 和 `ri_5036`。

## 7. 带动力运行门槛

- 物理急停已安装并由现场人员可触达。
- 电机串口和腿部身份已逐路确认。
- IMU 坐标、姿态和健康状态正确。
- 电机反馈、控制模式、PD 增益和力矩限制已验证。
- RKNN Runtime、驱动和模型版本匹配。
- 若使用 CPU locomotion，ONNX Runtime 已启用且实测 `max_inference_ms` 小于 50 Hz 的 20 ms 周期；
  FLIP 仍需单独确认 RKNN 模型加载和运行时可用。
- 软件 executor/RL gate 已由负责人明确开启。
- 机器人处于支撑或受控测试条件，人员和障碍物已清离。

任何“待确认”项目都应保持 fail-closed，不通过手工改参数绕过。

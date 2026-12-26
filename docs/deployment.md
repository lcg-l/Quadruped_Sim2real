# 主控板部署

## 1. 适用环境

当前部署目标为 Ubuntu 22.04、ROS 2 Humble 和 ARM64 主控板。RK3588 使用 RKNPU2/RKNN；NVIDIA Orin 的无视觉策略使用 ONNX Runtime CPU，视觉策略使用 ONNX Runtime CUDA GPU。开发机可以用于构建、模型检查和无动力测试，但不能代替目标板验证。

## 2. 部署前准备

在主控板确认：

```bash
uname -m
printenv ROS_DISTRO
test -e /dev/ttyS7  # RK3588
ls -l /dev/serial/by-id/
```

Orin 上 Yesense 使用 `config/devices.yaml` 的 `platforms.orin` CP2102N by-id 路径；
RK3588 使用同一文件的 `platforms.rk3588` `/dev/ttyS7`。部署脚本自动选择对应平台段。

然后同步当前工作区，参照 [实机镜像依赖清单](image_dependencies.md) 核对 ROS 和系统依赖。
RK3588 使用 [RK3588 环境与依赖](dependencies_rk3588.md)，Orin 使用
[Orin 环境与依赖](dependencies_orin.md)，不得交叉安装。在定制系统上先检查安装计划，
确认不会变更原厂内核、设备树及 BSP：

```bash
rosdep check --from-paths src --ignore-src --rosdistro humble
rosdep install --simulate --from-paths src --ignore-src --rosdistro humble
```

确认安装计划后补齐依赖，并在板端原生构建：

```bash
rosdep install --from-paths src --ignore-src --rosdistro humble
./scripts/build.sh
PYTHONPATH=src/quadruped_config \
  python3 -m pytest -q src/quadruped_config/test
source install/setup.bash
```

不要只同步旧的 ROS 1 或旧 `policy/` 目录；当前模型和配置位于 `robot/<robot>/`。

RK3588 的 `.rknn` 必须在实际 RK3588 板上使用系统 Python 与 `rknn-toolkit2 2.3.2` 转换；
不要在 Orin 或通用开发机转换后直接替换板端工件。Orin 不安装 RKNN Toolkit2，只加载 `.onnx`，
其 CUDA、cuDNN 与 ONNX Runtime GPU 必须匹配当前 JetPack。

## 3. 设备和模型检查

按以下顺序检查，任何一项失败都不要进入带动力运行：

1. 确认四路电机串口稳定路径和物理腿身份。
2. 确认手柄设备路径和按钮映射。
3. 单独启动 IMU 或部署 launch，检查 `/imu/data`。
4. 使用反馈脚本检查 12 个电机状态。
5. 检查 locomotion 与 Flip 的模型、配置和参考文件。
6. 在目标板确认平台对应运行时和模型加载：RK3588 检查 RKNN Runtime/驱动；Orin 检查 GPU 版 ONNX Runtime、CUDA provider 及 CUDA/cuDNN。
7. 使用视觉策略时，确认 D435i 深度话题持续发布、画面方向与深度单位正确，并核对相机安装外参。

北通 A2P3A 接收器的适配器会同时打开 `js*` 和 `event*` 设备。主机镜像需要在仓库外
维护本机 udev 规则，并让 SSH 与 systemd 部署用户能够读取两类节点。规则变更后执行：

```bash
sudo udevadm control --reload-rules
sudo udevadm trigger --subsystem-match=input
```

重新插拔接收器后，用 `ls -l /dev/input/js0 /dev/input/event*` 确认对应设备属于
`plugdev` 且组权限包含读写。建议本机规则只匹配北通接收器的原生 `20bc:511c` 和
XInput `045e:028e` 两种枚举模式，并在 XInput 模式核对 USB manufacturer `BEITONG`，
避免放宽其他 Xbox 兼容设备的权限。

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

脚本自动识别主控平台并选择推理后端：

```bash
./scripts/deploy.sh       # RK 全部 NPU；Orin 无视觉 CPU、视觉 GPU
./scripts/deploy.sh npu   # 显式选择 RKNN
./scripts/deploy.sh cpu   # 显式选择 ONNX Runtime
```

### D435i 视觉策略自动选择

`deploy.launch.py` 默认使用 `vision_policy:=auto`：

- Linux USB 设备中检测到 Intel RealSense D435i 时，启动 `realsense2_camera`，并按平台加载
  `policy.rknn`（RK3588）或 `policy.onnx`（Orin）；
- 未检测到 D435i 时，不启动相机节点；Orin 继续使用 CPU 盲走模型；
- 视觉模式下只有收到新鲜的 `/camera/camera/depth/image_rect_raw` 后才允许进入 TROT；运行中深度流
  超时会触发停止保护。

可显式覆盖自动选择：

```bash
./scripts/deploy.sh vision_policy:=off  # 即使连接相机也使用盲走模型
./scripts/deploy.sh vision_policy:=on   # 要求相机和平台对应视觉模型必须可用
```

视觉模型按元数据要求使用两帧约 `100 ms` 间隔的平面深度，预处理为 `2 x 23 x 44`。当前模型的
名义相机外参是机身坐标前方 `0.174 m`、上方 `0.041 m`、下俯 `28°`；实机安装偏差应控制在训练
随机化范围内。视觉模式还要求安装 ROS 2 包 `realsense2_camera`。

RK3588 的 Trot、视觉、起身、打滚、倒立、手倒立和四方向 Flip 均使用 RKNN/NPU。Orin 的无视觉 Trot、起身、打滚、倒立、手倒立和 Flip 使用 ONNX Runtime CPU，只有 D435i 视觉 Trot 显式注册 ONNX Runtime CUDA GPU；GPU provider 不可用时视觉策略拒绝加载，但 CUDA EP 不接管的少量形状或辅助节点允许由 CPU EP 执行。IMU 仍由独立的
Yesense 节点发布。locomotion 和 Flip 使用独立线程和独立策略状态，不能用其中一个 runner
的加载结果推断另一个是否可用。两类策略默认均为 `50 Hz`，应结合 `[Timing]` 日志和
`/imu/data` 频率分别确认策略周期与传感器状态。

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
SIM2REAL_ROBOT_NAME=ri_5036 ./scripts/deploy.sh
```

型号专用硬件、软件、locomotion 和 Flip 文件必须成组使用。当前 launch 层只接受 `ri_4530` 和 `ri_5036`。

## 7. 带动力运行门槛

- 物理急停已安装并由现场人员可触达。
- 电机串口和腿部身份已逐路确认。
- IMU 坐标、姿态和健康状态正确。
- 电机反馈、控制模式、PD 增益和力矩限制已验证。
- 平台运行时与模型匹配：RK3588 为 RKNN/驱动/`.rknn`；Orin 为 GPU 版 ONNX Runtime/`.onnx`，并确认视觉会话加载 CUDA provider、无视觉会话保持 CPU。
- 所有策略模型均已成功加载，且实测 `max_inference_ms` 小于 50 Hz 的 20 ms 周期。
- 软件 executor/RL gate 已由负责人明确开启。
- 机器人处于支撑或受控测试条件，人员和障碍物已清离。

任何“待确认”项目都应保持 fail-closed，不通过手工改参数绕过。

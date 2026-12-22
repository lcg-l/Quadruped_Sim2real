# 构建与验证

## 1. 环境要求

- Ubuntu 22.04（实机为 RK3588/aarch64 或 NVIDIA Orin/aarch64）
- ROS 2 Humble
- `colcon` 和 `python3-colcon-common-extensions`
- C++17、ament_cmake、rclcpp/rclpy 和 rosidl
- `libopencv-dev`、`libserialport-dev`、`libyaml-cpp-dev`、Boost 和 PyYAML
- RK3588 需要可用的 RKNN 驱动及仓库内置 Runtime；Orin 需要与 JetPack/CUDA 匹配的 ARM64 GPU 版 ONNX Runtime

完整的系统、ROS、开发库、相机和诊断依赖及镜像核对命令见 [实机镜像依赖清单](image_dependencies.md)。

每个新终端先执行：

```bash
source /opt/ros/humble/setup.bash
```

## 2. 依赖与构建

```bash
rosdep check --from-paths src --ignore-src --rosdistro humble
rosdep install --simulate --from-paths src --ignore-src --rosdistro humble
```

在定制系统上审查依赖安装计划，确认内核、设备树和 BSP 不受影响后补齐缺失依赖，再运行：

```bash
rosdep install --from-paths src --ignore-src --rosdistro humble
export SIM2REAL_ONNXRUNTIME_ROOT=/opt/onnxruntime-gpu  # 仅 Orin
./scripts/build.sh
source install/setup.bash
```

构建脚本默认使用 Release 和顺序 executor，输出目录为 `build/`、`install/` 和 `log/`。

常用选项：

```bash
./scripts/build.sh --dry-run
./scripts/build.sh --build-type Debug
./scripts/build.sh --cmake-arg -DQUADRUPED_POLICY_USE_RKNN=OFF

# 非 AArch64 主机可显式关闭两个 RKNN 后端进行纯逻辑测试
./scripts/build.sh --cmake-arg -DQUADRUPED_POLICY_USE_RKNN=OFF \
  --cmake-arg -DQUADRUPED_FLIP_POLICY_USE_RKNN=OFF
```

当前仓库的 Python 测试未注册到 colcon。构建后从仓库根目录运行：

```bash
PYTHONPATH=src/quadruped_config \
  python3 -m pytest -q src/quadruped_config/test
```

## 3. Launch 检查

不访问硬件的参数检查：

```bash
ros2 launch quadruped_deploy deploy.launch.py --show-args
```

部署、反馈和调零 launch 会从安装空间加载配置；源码态通过脚本显式传入仓库中的 `config/` 和 `robot/<robot>/`。

## 4. RKNN 构建边界

`src/rknn_runtime/` 统一安装 `rknn_api.h`、`librknnrt.so` 和版本信息；`src/onnx_runtime/` 可安装仓库内置 CPU Runtime，也可通过 `SIM2REAL_ONNXRUNTIME_ROOT` 引用外部 ARM64 GPU Runtime。Orin 构建会检查 `libonnxruntime_providers_cuda.so`，普通策略仍创建 CPU 会话，视觉策略要求 CUDA provider 且禁止 CPU fallback。

运行库版本和文件哈希见 `src/rknn_runtime/rknn/runtime_version.json`。当前记录为 Runtime `2.3.2`、aarch64，驱动记录为 `0.9.8`；这些记录不替代目标板现场查询。

## 5. 验证层级

1. **静态配置验证**：YAML、launch 参数、模型文件名和张量形状。
2. **主机单元/集成测试**：FSM、观测拼接、动作限幅、串口传输和日志组件。
3. **无动力推理验证**：检查 ONNX/RKNN 输出一致性和 runner 初始化。
4. **目标板验证**：检查 RKNN 驱动、设备权限、串口/CAN、IMU 和电机反馈。
5. **受控实机验证**：在物理急停、支撑、限力和人工监护条件下验证姿态与运动。

前三级通过不能推导出后两级安全或运动成功。

## 6. 常见构建问题

- 已 source 其他 ROS 发行版：打开干净终端，只 source Humble。
- 缺少 `install/setup.bash`：先完成 `./scripts/build.sh`。
- 找不到 `OpenCVConfig.cmake`：核对 [镜像依赖清单](image_dependencies.md) 中的 `libopencv-dev`。
- x86_64 链接 RKNN：关闭策略 RKNN 选项，或在 RK3588/aarch64 主机原生构建。
- 配置修改后行为未变化：重新构建或确认 launch 使用的是预期安装空间配置，并重启节点。

# 构建与验证

## 1. 环境要求

- Ubuntu 22.04
- ROS 2 Humble
- `colcon` 和 `python3-colcon-common-extensions`
- C++17、ament_cmake、rclcpp/rclpy 和 rosidl
- locomotion 使用 NPU 时，RK3588/aarch64 主机需要可用的 RKNN 驱动
- CPU 后端需要工作区中的 `onnx_runtime` ROS 包

每个新终端先执行：

```bash
source /opt/ros/humble/setup.bash
```

## 2. 依赖与构建

```bash
rosdep install --from-paths src --ignore-src --rosdistro humble -r -y
./scripts/build.sh
source install/setup.bash
```

构建脚本默认使用 Release 和顺序 executor，输出目录为 `build/`、`install/` 和 `log/`。

常用选项：

```bash
./scripts/build.sh --dry-run
./scripts/build.sh --build-type Debug
./scripts/build.sh --cmake-arg -DQUADRUPED_POLICY_USE_RKNN=OFF

# 非 AArch64 主机可显式关闭 locomotion CPU/NPU 后端进行纯逻辑测试
./scripts/build.sh --cmake-arg -DQUADRUPED_POLICY_USE_RKNN=OFF \
  --cmake-arg -DQUADRUPED_POLICY_USE_ONNXRUNTIME=OFF
```

当前仓库的 Python 测试未注册到 colcon。构建后从仓库根目录运行：

```bash
PYTHONPATH=src/quadruped_config:src/quadruped_ble \
  python3 -m pytest -q src/quadruped_config/test src/quadruped_ble/test
```

## 3. Launch 检查

不访问硬件的参数检查：

```bash
ros2 launch quadruped_deploy deploy_ri_4530.launch.py --show-args
```

部署、反馈和调零 launch 会从安装空间加载配置；源码态通过脚本显式传入仓库中的 `config/` 和 `robot/<robot>/`。

## 4. RKNN 构建边界

`src/rknn_runtime/` 统一安装 `rknn_api.h`、`librknnrt.so` 和版本信息。直接调用 RKNN C API 的 ROS 包必须依赖 `rknn_runtime`。Flip 四个方向统一使用 ONNX，不依赖 RKNN；locomotion 的 NPU 后端仍使用 RKNN。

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
- x86_64 链接 RKNN：关闭策略 RKNN 选项，或在 RK3588/aarch64 主机原生构建。
- 配置修改后行为未变化：重新构建或确认 launch 使用的是预期安装空间配置，并重启节点。

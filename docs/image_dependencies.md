# 实机镜像依赖清单

适用于本工程 RI-4530、RI-5036 的 RK3588 或 NVIDIA Orin 主控板。以 Ubuntu 22.04 (Jammy) ARM64、ROS 2 Humble 和主控板原厂 BSP 为基础，覆盖工作区构建、NPU/CPU/GPU 推理、硬件工具、实体手柄、D435i 视觉、systemd 自启及软件诊断。

可直接用于镜像对照的 APT 软件包列表为 [image_apt_packages.txt](image_apt_packages.txt)。列表包含完整功能镜像所需的直接软件包及常用工具。APT、ROS 软件包和 SDK 各自的传递依赖由其包管理器解析。镜像验收时应另行保存完整的已安装包名、版本和体系结构，作为该镜像的精确依赖快照。

## 1. 基础系统与驱动

| 检查项 | 要求 |
| --- | --- |
| 系统 | Ubuntu 22.04 LTS，`jammy`，ARM64 用户空间（`dpkg --print-architecture` 为 `arm64`） |
| 主控板 | RK3588 或 NVIDIA Orin；运行内核、DTB/DTBO、引导程序、BSP、固件和内核模块均沿用已验证的原厂镜像版本 |
| 推理加速 | RK3588 使用 RKNPU2；Orin 使用 JetPack 提供的 CUDA/cuDNN，并为视觉策略提供 ONNX Runtime CUDA provider |
| UART / USB CDC-ACM | 四路电机通信板能生成稳定 `/dev/serial/by-id/` 路径，支持 4000000 baud；默认 Yesense IMU 为 `/dev/ttyS7`、460800 baud |
| 手柄 | Linux input/joystick 子系统，XInput 手柄需要可用的 `xpad` 驱动；默认读取 `/dev/input/js0` |
| USB 相机 | D435i 可被 USB 设备枚举，具备匹配的 librealsense SDK 和设备访问规则 |
| 系统服务 | systemd、system D-Bus、udev、`/proc`；部署用户与服务用户能够访问相应串口、手柄、NPU 和相机 |

针对定制系统，制作镜像时保留已验证的内核和设备树，不通过通用 Ubuntu 内核、RealSense DKMS 或内核补丁替换 BSP。安装用户态依赖前先模拟 APT 事务，核查待安装、升级和删除的软件包。

现场设备名和串口身份以 [共享设备配置](../config/devices.yaml) 与 [手柄配置](../config/joy.yaml) 为准。镜像迁移到其他机器时需重新核对设备访问权限和物理身份。

## 2. 编译环境与原生依赖

| 依赖 | Ubuntu 软件包/版本要求 | 用途 |
| --- | --- | --- |
| C/C++ 编译器及 Make | `build-essential`（Jammy 系统 GCC/G++ 11，工程要求 C++17） | 编译整个 C++ 工作区 |
| CMake | `cmake`，工程要求 3.16 及以上 | ament CMake 构建 |
| Python | Ubuntu 系统 Python 3.10，`python3-dev`、`python3-setuptools`、`python3-wheel`、`python3-pip`、`python3-venv` | ROS Python 扩展、ament Python 包及工具 |
| colcon / rosdep | `python3-colcon-common-extensions`、`python3-rosdep` | 工作区构建及依赖解析 |
| ROS 接口生成 | `python3-empy`、`python3-lark`（采用 ROS Humble/Jammy 对应版本） | rosidl 消息生成 |
| libserialport | `libserialport-dev` | `livelybot_serial`、`yesense_imu` 的串口通信 |
| yaml-cpp | `libyaml-cpp-dev` | `quadruped_policy`、`quadruped_flip_policy` 配置解析 |
| Boost | `libboost-all-dev`，实际使用 `libboost-thread-dev` 与 Boost 头文件 | Yesense IMU |
| OpenCV C++ | `libopencv-dev`（Jammy OpenCV 4.5.4） | `quadruped_deploy` 的深度预处理，链接 `core` 和 `imgproc` |
| PyYAML | `python3-yaml` | `quadruped_config`、ROS launch、硬件工具参数解析 |
| 系统工具 | `bash`、`coreutils`、`util-linux`（`flock`）、`procps`（`pgrep`）、`systemd`、`udev`、`sudo` | 部署、停止、硬件互斥及开机服务 |

OpenCV 是当前 `quadruped_deploy` 的编译期必需依赖。即使在 launch 阶段关闭视觉策略，仍需提供 `OpenCVConfig.cmake`、开发头文件和链接库。`libtiff-dev`、`libtiffxx5`、FFmpeg、TBB、PNG/JPEG 等是 OpenCV APT 软件包可能安装的传递依赖，应随 `libopencv-dev` 一并解析并保存在镜像包版本清单中。已有 TIFF 运行库时要确保开发包和运行库版本匹配。

## 3. ROS 2 Humble

基础软件包为 `ros-humble-ros-base`，镜像中应包含 `/opt/ros/humble/setup.bash`。完整依赖对应关系如下，具体 APT 包名均已列在 [image_apt_packages.txt](image_apt_packages.txt) 中。

| 子系统 | ROS 包 |
| --- | --- |
| 构建、包索引 | `ament_cmake`、`ament_cmake_python`、`ament_index_python`；Python 包采用 setuptools 及 `ament_python` 构建类型 |
| ROS 接口与消息 | `rosidl_default_generators`、`rosidl_default_runtime`、`builtin_interfaces`、`std_msgs`、`geometry_msgs`、`sensor_msgs`、`nav_msgs`、`visualization_msgs` |
| 节点与参数 | `rclcpp`、`rclpy`、`rcl_interfaces`、`tf2` |
| 启动与 CLI | `launch`、`launch_ros`、`ros2cli`、`ros2launch`、`ros2run`、`ros2topic` |
| DDS | Humble 默认可使用 `rmw_fastrtps_cpp`；如原厂镜像已使用其他 RMW，需要保留并记录实际验证通过的实现及环境设置 |
| 调试与可视化 | `message_filters`（电机误差记录）、`rviz2`（IMU RViz 启动入口） |
| D435i | `realsense2_camera`、`realsense2_camera_msgs`、`realsense2_description`、匹配的 `librealsense2` |

包依赖的机器可读声明位于 `src/*/package.xml`，对应 CMake 的 `find_package`、Python 导入和运行入口。APT 依赖键可对照 [rosdep 官方规则](https://github.com/ros/rosdistro/tree/master/rosdep)，Humble 软件包发行记录见 [Humble distribution.yaml](https://github.com/ros/rosdistro/blob/master/humble/distribution.yaml)。

## 4. 随工作区安装的运行库与策略

| 工件 | 版本及来源 | 用途 |
| --- | --- | --- |
| RKNN Runtime | `2.3.2`，ARM64，`src/rknn_runtime/rknn/`；驱动验证记录与文件哈希见 [runtime_version.json](../src/rknn_runtime/rknn/runtime_version.json) | RK3588 上的 locomotion、视觉、姿态和四向空翻 NPU 推理 |
| ONNX Runtime | ARM64 GPU 构建，版本必须匹配目标 JetPack/CUDA；`SIM2REAL_ONNXRUNTIME_ROOT` 指向安装根 | Orin 上无视觉策略的 CPU 推理和视觉策略的 CUDA GPU 推理 |
| 系统运行库 | `libc6`、`libstdc++6`、`libgcc-s1` | 两种预编译 ARM64 库的基础 ELF 依赖 |
| 项目策略与配置 | `config/`、选定的 `robot/<robot>/hardware/`、`software/`、`policy/` | 部署所需的完整型号配置和 `.rknn`/`.onnx` 模型、Flip 参考 CSV 及视觉策略 JSON |

完整镜像应同时保留两种模型工件。RK3588 使用仓库 RKNN Runtime；Orin 必须提供含 `libonnxruntime_providers_cuda.so` 的 GPU 版 ONNX Runtime，仓库当前自带的 CPU-only 二进制不能用于视觉 GPU 推理。

## 5. D435i 视觉支持

完整视觉镜像使用 ROS 软件源的 `ros-humble-librealsense2` 和 `ros-humble-realsense2-camera` 等匹配软件包。保持相机 SDK、ROS wrapper、相机固件和 BSP 的版本组合一致，并保存经验证的 USB 权限规则。

如果标准 ROS 软件包在定制内核上无法工作，可使用经过验证且以 RSUSB (`FORCE_RSUSB_BACKEND=ON`) 构建的 librealsense 与对应 ROS wrapper，并将实际 SDK 版本、安装路径和构建选项记入镜像记录。该方案避免为了相机而更新定制内核。相关安装方式见 [RealSense ROS 官方仓库](https://github.com/realsenseai/realsense-ros) 与 [librealsense 安装说明](https://github.com/realsenseai/librealsense/blob/master/doc/installation.md)。

视觉策略还需要相机在 USB 总线上可用、ROS 深度话题正确，以及匹配的策略文件和相机外参；详情见 [主控板部署](deployment.md)。

## 6. 诊断、测试与模型转换

| 用途 | 依赖 |
| --- | --- |
| 单元测试 | `python3-pytest` |
| 观测日志读取 | `python3-numpy` |
| 电机误差记录及绘图 | `python3-matplotlib`、`ros-humble-message-filters`、ROS Python 环境 |
| 板端硬件及网络诊断 | `usbutils`、`iproute2`、`joystick`、`evtest`、`openssh-server` |
| 图形化 IMU 诊断 | `ros-humble-rviz2`，可用的图形环境及 BSP GPU/OpenGL 支持 |

下列依赖用于开发机/模型转换环境，可按需在镜像外独立准备虚拟环境，Python 和架构须与所选 RKNN Toolkit2 wheel 兼容。板端已有 RKNN 工件时无需安装训练或转换工具。

| Python 包/工具 | 用途 |
| --- | --- |
| `numpy`、`PyYAML` | 模型契约、NPZ 参考轨迹和配置读取 |
| `onnx` | ONNX 图读取、校验和转换 |
| `onnxruntime` | Flip 模型转换前 CPU 一致性验证，与仓库 C++ `onnx_runtime` 包独立 |
| `rknn-toolkit2` | `rknn.api.RKNN` 主机转换工具，使用与运行库及目标平台匹配的版本，当前运行库基准为 2.3.2，目标为 RK3588 |

训练检查点导出依赖训练工程自己的 Python/PyTorch 环境。本仓库模型转换入口接收 ONNX，训练软件包不属于实机部署镜像的必需依赖。

## 7. 镜像制作及核对命令

以下命令用于检查软件包和环境，不执行系统更新。先核对基础系统与定制内核身份，然后检查 APT 软件包版本。

```bash
uname -a
dpkg --print-architecture
cat /etc/os-release
awk '!/^#/ && NF {print $1}' docs/image_apt_packages.txt | \
  xargs dpkg-query -W -f='${db:Status-Abbrev}\t${binary:Package}\t${Version}\n'
```

如果某些依赖缺失，模拟解析完整功能镜像的软件包，核查事务中有无引导程序、内核、设备树、固件等变更，再按实际配置安装必要的用户态依赖。该步骤可使用已配置的 Ubuntu/ROS Jammy 软件源或制作镜像时保存的包缓存。

```bash
awk '!/^#/ && NF {print $1}' docs/image_apt_packages.txt | \
  xargs sudo apt-get -s --no-install-recommends --no-remove install
```

ROS 依赖检查（使用已初始化的 rosdep 数据库）及构建验证：

```bash
source /opt/ros/humble/setup.bash
rosdep check --from-paths src --ignore-src --rosdistro humble
./scripts/build.sh
source install/setup.bash
ros2 launch quadruped_deploy deploy.launch.py --show-args
PYTHONPATH=src/quadruped_config \
  python3 -m pytest -q src/quadruped_config/test
```

镜像验收后保存精确包版本清单与内核身份。同时记录 BSP/DTB 版本、udev 规则、相机 SDK/固件、RKNN runtime/driver 和工程 Git 版本。以下命令可记录全部已安装软件包（包括 APT 传递依赖）：

```bash
dpkg-query -W -f='${db:Status-Abbrev}\t${binary:Package}\t${Version}\t${Architecture}\n' | \
  awk '$1 == "ii" {print $2 "\t" $3 "\t" $4}' | LC_ALL=C sort > image-installed-packages.tsv
uname -a > image-kernel.txt
git rev-parse HEAD > image-project-version.txt
```

完成无硬件构建和参数检查后，按 [构建与验证](build_and_validation.md) 和 [主控板部署](deployment.md) 进行对应的板端验收。

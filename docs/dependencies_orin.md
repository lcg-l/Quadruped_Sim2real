# NVIDIA Orin 环境与依赖

本清单只用于 Ubuntu 22.04、ROS 2 Humble、AArch64 的 NVIDIA Orin。不要在 RK3588
上执行，也不要安装 `rknn-toolkit2`。JetPack、CUDA、cuDNN、内核和固件必须来自当前
已验证的 NVIDIA BSP 镜像。

## APT、ROS 2 与 CUDA 开发组件

先模拟安装事务，确认不会替换内核、设备树、引导程序或 BSP：

```bash
sudo apt-get --simulate --no-install-recommends --no-remove install \
  bash coreutils util-linux procps systemd udev sudo \
  libc6 libstdc++6 libgcc-s1 build-essential cmake pkg-config git \
  ca-certificates curl tar openssl \
  python3 python3-dev python3-pip python3-setuptools python3-wheel \
  python3-colcon-common-extensions python3-rosdep python3-yaml \
  python3-empy python3-lark \
  libserialport-dev libyaml-cpp-dev libboost-all-dev libboost-thread-dev \
  libopencv-dev \
  ros-humble-ros-base ros-humble-ament-cmake ros-humble-ament-cmake-python \
  ros-humble-ament-index-python ros-humble-rosidl-default-generators \
  ros-humble-rosidl-default-runtime ros-humble-rclcpp ros-humble-rclpy \
  ros-humble-rcl-interfaces ros-humble-builtin-interfaces \
  ros-humble-std-msgs ros-humble-geometry-msgs ros-humble-sensor-msgs \
  ros-humble-nav-msgs ros-humble-visualization-msgs ros-humble-tf2 \
  ros-humble-launch ros-humble-launch-ros ros-humble-ros2cli \
  ros-humble-ros2launch ros-humble-ros2run ros-humble-ros2topic \
  ros-humble-rmw-fastrtps-cpp \
  ros-humble-librealsense2 ros-humble-realsense2-camera \
  ros-humble-realsense2-camera-msgs ros-humble-realsense2-description \
  python3-pytest python3-numpy python3-matplotlib \
  ros-humble-message-filters ros-humble-rviz2 \
  usbutils iproute2 joystick evtest openssh-server \
  cuda-compiler-12-6 cuda-libraries-dev-12-6 libcudnn9-dev-cuda-12
```

确认安装计划后，将 `--simulate` 改为 `--yes` 执行安装。

## 系统 Python

Orin 只需要 ONNX 文件检查依赖，不安装 Python GPU Runtime 或 RKNN Toolkit2：

```bash
test "$(uname -m)" = aarch64
/usr/bin/python3 -m pip install --user protobuf==3.20.3 onnx==1.16.1
/usr/bin/python3 -c 'import onnx; print(onnx.__version__)'
```

## ONNX Runtime CPU+CUDA

工程固定使用在当前 Orin 上原生构建的 ONNX Runtime 1.31.1 完整套件：

```bash
./scripts/build_onnxruntime_orin.sh
./scripts/build.sh
```

脚本在独立目录构建，将 `/opt/onnxruntime-gpu` 更新为指向新版本安装目录的稳定链接；
安装前执行 1000 次 CPU 推理和一次 CUDA 推理。只有使用非默认安装位置时才需要设置
`SIM2REAL_ONNXRUNTIME_ROOT`。

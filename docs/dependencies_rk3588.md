# RK3588 环境与依赖

本清单只用于 Ubuntu 22.04、ROS 2 Humble、AArch64 的 RK3588 主控板。不要在
NVIDIA Orin 上执行。RKNPU 内核、固件和驱动必须来自已验证的 Rockchip BSP 镜像。

## APT 与 ROS 2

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
  usbutils iproute2 joystick evtest openssh-server
```

确认安装计划后，将 `--simulate` 改为 `--yes` 执行安装。

## 系统 Python 与 RKNN Toolkit2

RKNN 模型必须在实际部署的 RK3588 板上转换。工程不使用虚拟环境，以下版本与仓库
RKNN Runtime 2.3.2 对齐：

```bash
test "$(uname -m)" = aarch64
/usr/bin/python3 -m pip install --user \
  numpy==1.26.4 protobuf==3.20.3 psutil==7.2.2 \
  ruamel.yaml==0.19.1 scipy==1.15.3 tqdm==4.70.2 \
  opencv-python==4.11.0.86 fast-histogram==0.14 \
  onnx==1.16.1 onnxoptimizer==0.3.8 onnxruntime==1.23.2 torch==2.2.0 \
  'rknn-toolkit2 @ https://raw.githubusercontent.com/airockchip/rknn-toolkit2/v2.3.2/rknn-toolkit2/packages/arm64/rknn_toolkit2-2.3.2-cp310-cp310-manylinux_2_17_aarch64.manylinux2014_aarch64.whl#sha256=73d0bb55d30ee00bbd9603331a4118da73a4e12fa9d9196200460d07d67c6a12'

/usr/bin/python3 -c \
  'import onnx; from rknn.api import RKNN; print(onnx.__version__)'
```

安装完成后通过唯一入口转换全部或指定模型：

```bash
./tools/model_convert/convert_all_policies.sh
./tools/model_convert/convert_all_policies.sh --model handstand --model inverted
```

# quadruped_config

`quadruped_config` 是工程级配置加载包，负责把 `config/` 和
`robot/<model>/` 下的 YAML 配置转换为 ROS 2 节点参数。它不创建 ROS 节点，
也不访问电机、IMU 或策略运行时。

## 职责

- 从 `robot/` 目录自动发现包含 `hardware/config.yaml` 的机器人型号。
- 根据 `robot_name` 解析型号目录及硬件、软件、locomotion、Flip 配置路径。
- 按现有顺序合并并展平 YAML：后加载文件覆盖同名参数。
- 保持 `robot.Serial_Ports` 的 `ids`、`roles`、`ports` ROS 参数表示不变。
- 为不修改的外部 `livelybot_bringup` launch 生成临时 ROS 2 参数文件。

## 配置组合

部署和硬件工具继续使用现有配置布局：

```text
config/devices.yaml
config/hardware.yaml
config/joy.yaml
robot/<robot_name>/hardware/config.yaml
robot/<robot_name>/software/config.yaml
robot/<robot_name>/policy/locomotion/config.yaml
robot/<robot_name>/policy/flips/config.yaml
```

`config/devices.yaml` 的 `platforms.rk3588` 和 `platforms.orin` 段保存两种
IMU 串口身份；加载器在展平 ROS 参数前只选取当前平台。硬件工具只需要合并：

```text
config/devices.yaml
robot/<robot_name>/hardware/config.yaml
```

新增同一控制族的机器人型号时，添加新的 `robot/<robot_name>/` 目录并提供硬件配置即可。
不再需要在 launch Python 中维护型号白名单。若 `robot/` 下有多个型号，必须通过
`SIM2REAL_ROBOT_NAME` 或显式 `robot_name` 选择；若 `robot_root` 已经指向具体型号目录，
则可以直接从目录名识别型号。

## API

```python
from quadruped_config import (load_device_parameters,
                              merged_hardware_parameters,
                              resolve_robot_paths)

paths = resolve_robot_paths('/workspace/robot', 'ri_4530')
devices = load_device_parameters('/workspace/config/devices.yaml', 'orin')
paths, parameters = merged_hardware_parameters(
    '/workspace/config', '/workspace/robot', 'ri_4530', platform='orin')
```

主要 API：

- `discover_robot_names(root)`：发现有效型号目录。
- `resolve_robot_paths(root, name)`：解析型号路径。
- `read_yaml(path)`：读取一个 YAML mapping。
- `flatten(data)`：转换为 ROS 2 参数名。
- `load_parameters(*paths)`：按顺序合并多个 YAML。
- `load_device_parameters(path, platform)`：加载共享设备配置和平台覆盖。
- `detect_target_platform(root)`：从设备树识别 RK3588 或 Orin。
- `merged_hardware_parameters(config_root, robot_root, robot_name, platform)`：生成硬件工具参数。
- `ros_parameter_file(parameters, path)`：生成标准 ROS 2 参数文件。

## 硬件工具入口

`hardware_tool` 不修改 `src/livelybot_bringup`。它生成临时参数文件，然后调用外部库
原有的 launch 文件：

```bash
ros2 run quadruped_config hardware_tool set-zero \
  --config-root ./config --robot-root ./robot/ri_4530 \
  --robot-name ri_4530 --motor-index -1

ros2 run quadruped_config hardware_tool feedback \
  --config-root ./config --robot-root ./robot/ri_4530 \
  --robot-name ri_4530 --once
```

工程脚本 `scripts/moter_set_zero.sh` 和 `scripts/moter_feedback.sh` 使用该入口，保留
原有的环境检查、硬件互斥锁和机器人环境变量。

## 设计边界

本包只负责配置发现、解析和转换。它不负责：

- 创建或管理 ROS 节点；
- 访问 UART/CAN；
- 执行零位设置或反馈查询；
- 读取策略模型；
- 校验机器人是否满足 12 自由度策略合同。

这些职责仍属于对应的部署节点、硬件外部库或策略组件。

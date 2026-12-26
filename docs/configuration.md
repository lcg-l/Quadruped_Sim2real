# 配置参考

## 1. 配置分层

当前配置按共享设置、机器人型号和策略工件分层：

```text
config/devices.yaml                         共享设备参数和 RK3588/Orin 串口分段
config/hardware.yaml                        共享关节顺序、方向和安全参数
config/joy.yaml                              手柄映射和速度命令限制
robot/<robot>/hardware/config.yaml           电机拓扑、型号、PD 参数
robot/<robot>/software/config.yaml           零位、姿态、关节限位和循环频率
robot/<robot>/policy/locomotion/trot/config.yaml        TROT SuperMimic 模型契约
robot/<robot>/policy/locomotion/handstand/config.yaml   HANDSTAND SuperMimic 模型契约
robot/<robot>/policy/rolls/config.yaml                  左右打滚 SuperMimic 模型契约
robot/<robot>/policy/flips/config.yaml       Flip 模型契约
```

部署 launch 会读取共享 YAML、机器人 YAML 和手柄 YAML，并将结果作为部署节点参数传入。修改配置后必须重启相关节点。

## 2. 设备配置

`config/devices.yaml` 包含：

- 四路电机通信串口的稳定 `/dev/serial/by-id` 路径。
- `serial_id` 与 `FL/FR/RL/RR` 身份的绑定。
- 电机波特率，当前为 `4000000`。
- Yesense 波特率、安装旋转和 frame id。
- IMU 到 `base_link` 的旋转和 frame id。

`platforms` 段集中保存两种 Yesense 端口：

- RK3588：`platforms.rk3588.yesense_port` 使用板载 `/dev/ttyS7`。
- NVIDIA Orin：`platforms.orin.yesense_port` 使用 CP2102N 的稳定
  `/dev/serial/by-id/` 路径，不依赖易变化的 `/dev/ttyUSB0` 编号。

当前 Orin 的 IMU 相对 RK3588 绕机器人 `base_link` 的 X 轴滚转 180°。RK3588
使用 `(roll, pitch, yaw)=(90°, 0°, 90°)`，Orin 对应使用
`(-90°, 0°, -90°)`。不能只把 roll 改成 `-90°` 并保留 `yaw=90°`；那样静止时
投影重力的 Z 分量仍可能正确，但策略看到的机身 X/Y 轴会同时反向。

`scripts/deploy.sh` 自动识别平台，配置加载器在展平 ROS 参数前只选取对应平台段。
更换 IMU 或 USB-UART 后必须更新该平台段中的路径，并先单独验证 `/imu/data`。

当前配置刻意不依赖 `/dev/ttyACM*` 枚举顺序。首次使用新通信板时，必须逐路用反馈确认物理腿身份后再允许运动。

## 3. 共享硬件配置

`config/hardware.yaml` 定义所有机器人共用的：

- 12 个关节名称和顺序。
- 电机方向。
- 默认关节姿态。
- 每个关节的动作缩放。
- 电机反馈超时、位置/速度阈值和启动宽限期。
- 进入 FSM 所需的 IMU 健康条件。

SuperMimic 和 Flip 的动作输出都必须按照该关节顺序解释；不能单独改变某个策略的顺序而不更新模型合同。

## 4. 机器人硬件和软件配置

`hardware/config.yaml` 定义 SDK 版本、CAN board/port 拓扑、电机型号、ID、控制类型、位置/力矩限制以及 `kp`/`kd`。

`software/config.yaml` 定义：

- 电气零位到 URDF 关节坐标的偏移。
- `sit_angles`。
- `joint_lower` 和 `joint_upper`。
- `pd_hz`、`rl_hz`、站立和趴下插值时间。

这些数值是部署参数，不等同于完成实机标定。修改 PD、限位或控制类型前必须有对应的硬件协议和台架证据。

## 5. 手柄配置

`config/joy.yaml` 同时描述 Linux joystick 设备、轴/按钮到 `sim2real_msg/Joy` 的映射，以及速度命令的范围和超时。
按钮组合对应的 FSM 事件、优先级和状态影响见 [FSM 状态机逻辑](fsm.md)；本节只记录底层设备映射。

当前 XInput 映射的关键按钮为：

| 功能 | 按钮 |
| --- | --- |
| A/B/X/Y | 0/1/2/3 |
| LB/RB | 4/5 |
| Back/Start | 6/7 |
| Center 停止 | 10 |

两只扳机必须同时超过阈值才接受模式命令。设备路径、死区和按键映射必须在无动力条件下核对。
适配器不仅读取 `js0`，还会读取对应 `event*` 节点，因此系统镜像必须在仓库外维护
适用于北通原生 `20bc:511c` 和 XInput `045e:028e` 两种模式的本机 udev 权限规则，
并允许部署用户访问两类节点。本仓库不分发主机级 udev 规则。

## 6. Launch 参数和环境变量

脚本通过 `runtime_common.sh` 设置：

```text
SIM2REAL_CONFIG_ROOT  默认仓库 config/
SIM2REAL_ROBOT_NAME   默认 ri_4530，可选 ri_5036
SIM2REAL_ROBOT_ROOT   默认 robot/<robot_name>/
SIM2REAL_POLICY_ROOT  默认选定机器人目录，保留兼容变量名
SIM2REAL_POLICY_NAME  默认 trot_supermimic
```

例如：

```bash
SIM2REAL_ROBOT_NAME=ri_5036 ./scripts/deploy.sh
```

当前硬件脚本使用共享文件锁，反馈、调零和部署不能并行占用设备。

## 7. 配置检查清单

- 四路串口路径存在且 `serial_id` 与物理腿一致。
- `robot_name`、电机型号和策略配置属于同一机器人。
- 12 个关节顺序与模型合同一致。
- IMU 端口、旋转和 frame id 已实测确认。
- 手柄设备路径和 XInput 映射已无动力验证。
- gate、watchdog、限力和电机模式的状态已由硬件负责人确认。

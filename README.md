# DreamWaQ ri_4438 Sim2Real

这是 `/home/lcg/DreamWaQ` 工程的 `ri_4438` 实机部署工作区。部署目标固定为
`ri_4438`，不再兼容原工程的 HIMLoco、ri_5036、单体 45/270 维策略或旧的
多策略动作接口。

## 模型接口

DreamWaQ 的 actor 并不是直接接收一帧观测。当前训练配置使用 CENet：

```text
45 维单步观测
  [base_ang_vel(3), projected_gravity(3), command(3),
   dof_pos(12), dof_vel(12), previous_action(12)]

5 帧 oldest-to-newest history -> encoder -> velocity mean(3) + latent mean(16)
                                                          \
                                                           actor -> 12 actions
```

部署端使用一个融合图完成 `encoder -> vel_mu/latent_mu -> actor`：

```text
RKNN input  : float32 [1, 225] = 5 * 45
RKNN output : float32 [1, 12]
history[最后 45 个值] = 当前单步观测
```

当前 policy bundle 位于 DreamWaQ 工程的：

```text
../DreamWaQ/legged_gym/logs/rough_ri_4438/exported/policies/
```

其中必须包含 `manifest.json`、`parameters.pkl` 以及六个
`*_dwaq.pt` 文件。部署端只使用确定性的 `vel_mu_dwaq.pt` 和
`latent_mu_dwaq.pt`，不会进行 latent 或 velocity sampling。

## 模型转换

在有 `torch`、`onnx` 和 `rknn-toolkit2` 的转换环境中运行：

```bash
cd /home/lcg/Sim2real_master
PYTHON_BIN=/path/to/python ./tools/model_convert/convert_model.sh
```

默认输入是相邻 DreamWaQ 工程中的 policy bundle，默认输出为：

```text
tools/model_convert/artifacts/dreamwaq_ri_4438.onnx
src/quadruped_deploy/policy/dreamwaq_ri_4438.rknn
```

也可以显式指定 bundle：

```bash
./tools/model_convert/convert_model.sh \
  --policy-dir /path/to/exported/policies \
  --target rk3588s
```

量化构建必须提供 calibration dataset：

```bash
./tools/model_convert/convert_model.sh \
  --quantize \
  --dataset /path/to/dataset.txt
```

转换脚本会拒绝错误的 robot、观测维度、历史长度、动作维度以及不完整或
hash 不匹配的 DreamWaQ bundle。

## 编译与运行

工作区需要 ROS Noetic、`joy`、`joy_teleop`、Yesense IMU 驱动和
RK3588s 对应的 `rknn/librknnrt.so`：

```bash
cd /home/lcg/Sim2real_master
./build.sh
./scripts/deploy.sh
```

默认设备是：

```text
电机串口: /dev/ttyACM*
IMU    : /dev/ttyS7
手柄   : /dev/input/js0
```

可以通过 launch 参数覆盖：

```bash
roslaunch quadruped_deploy deploy_ri_4438.launch \
  policy_path:=/path/to/dreamwaq_ri_4438.rknn \
  imu_port:=/dev/ttyS7 \
  joy_dev:=/dev/input/js0
```

## 控制链

```text
IMU /imu/data ─┐
Joy /joy_msg  ─┼─> quadruped_deploy_node
cmd /cmd_vel  ─┘       ├─ PD/PVT 1000 Hz
                       └─ DreamWaQ RKNN 50 Hz
                              └─ 12 motors via CAN-FD
```

实机节点使用 DreamWaQ 当前 RI 参数：

```text
action_scale : 0.15381525329142837
kp / kd      : 32.50652905356971 / 2.06942991271352
cmd_scale    : [2.0, 2.0, 0.25]
```

策略动作按以下公式解码：

```text
target_q = action * action_scale + default_angles
```

关节方向、零位、URDF 限位和被动阻尼/摩擦补偿见
`src/quadruped_deploy/config/ri_4438.yaml`；电机 CAN 拓扑见
`src/quadruped_deploy/config/ri_4438_hardware.yaml`。

## 手柄状态机

所有模式切换都需要同时按住 LT 和 RT：

| 操作 | 状态 |
| --- | --- |
| Start | 进入 STAND |
| LB | STAND 与 RUN 间切换 |
| RB | 进入 SIT |
| Center | 紧急回到 IDLE |
| 左摇杆 | `vx` / `vy` |
| 右摇杆水平轴 | `wz` |

RUN 只能从 STAND 进入。启动流程是：

```text
LT+RT+Start -> 等待起立完成 -> LT+RT+LB -> RUN
```

## 电机调零与反馈

先把机器人摆到 `motor_zero_angles` 对应姿态
`[0.0, 0.9, -1.8] × 4`，并停止其它电机控制节点：

```bash
./scripts/set_zero.sh
./scripts/feedback.sh
```

部署停止：

```bash
./scripts/stop.sh
```

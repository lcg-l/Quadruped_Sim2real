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

当前策略文件位于本仓库根目录的 `pt/`：

```text
pt/
├── actor_dwaq.pt
├── encoder_dwaq.pt
├── latent_mu_dwaq.pt
├── latent_var_dwaq.pt
├── vel_mu_dwaq.pt
└── vel_var_dwaq.pt
```

ONNX/RKNN 转换阶段只需要其中四个均值/策略文件；生成 `.rknn` 后，
实机部署只读取 RKNN 模型。`latent_var_dwaq.pt` 和 `vel_var_dwaq.pt`
用于 latent/velocity sampling，当前确定性部署不会加载它们。

## 模型转换

在有 `torch`、`onnx` 和 `rknn-toolkit2` 的转换环境中运行：

```bash
cd /home/hightorque/Sim2real
./tools/model_convert/convert_model.sh
```

脚本会优先使用仓库内的 `.venv-rknn/bin/python`；如果该环境不存在，
则回退到 `python3`。也可以手动激活环境或显式指定真实的 Python 路径：

```bash
source .venv-rknn/bin/activate
./tools/model_convert/convert_model.sh

# 或者
PYTHON_BIN=/实际路径/bin/python ./tools/model_convert/convert_model.sh
```

其中 `/实际路径/bin/python` 只是示例占位符，不能直接原样执行。

默认输入是本仓库 `pt/` 中的策略文件，默认输出为：

```text
tools/model_convert/artifacts/dreamwaq_ri_4438.onnx
src/quadruped_deploy/policy/dreamwaq_ri_4438.rknn
```

也可以显式指定策略文件目录：

```bash
./tools/model_convert/convert_model.sh \
  --policy-dir /path/to/policy-files \
  --target rk3588
```

量化构建必须提供 calibration dataset：

```bash
./tools/model_convert/convert_model.sh \
  --quantize \
  --dataset /path/to/dataset.txt
```

转换脚本会检查四个必需的 TorchScript 文件，并校验融合模型的输入输出维度。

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
RUN kp / kd  : 32.50652905356971 / 0.1
STAND kp / kd: 10 / 0.6
cmd_scale    : [2.0, 2.0, 0.25]
```

站立和蹲下默认对关节速度做一阶低通，再将 `stand_sit_kd` 作为外部阻尼
力矩发送；此时电机内部原始速度 D 环的 `Kd` 为零。滤波时间常数和开关见
`stand_sit_kd_filter_tau`、`stand_sit_kd_filter_enabled`。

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

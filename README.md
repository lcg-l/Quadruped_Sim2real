# Quadruped_Sim2real

针对 **HTDW-4438** 四足机器人的精简 sim2real 部署框架，从原 sim2real_master 工程中
抽取四足相关部分重构而成，去掉了 pi / pi_plus / hi 等所有人形机器人的配置、控制器、策略与 launch，目录结构清晰、依赖最小、运行效率高。

## 目录结构

```
Quadruped_Sim2real/
├── build.sh                  一键编译
├── policy1.pt                策略 1 TorchScript 模型（默认策略）
├── policy2.pt                策略 2 TorchScript 模型
├── actions/                  可复用关键帧动作组
│   ├── action_sequence.h     通用动作序列器
│   ├── quadruped_jump.h      四足串联跳跃动作
│   └── quadruped_stair_step.h  X/Y 两段式上楼梯动作
├── tools/
│   ├── model_convert/        模型转换工具 (PT -> ONNX -> RKNN)
│   │   ├── convert_model.sh  一键转换脚本
│   │   ├── pt2onnx.py        PT 转 ONNX
│   │   └── onnx2rknn.py      ONNX 转 RKNN
│   └── motor_error_debug/    电机误差记录与图像 debug
│       ├── record_motor_errors.py
│       └── motor_error_logs/ CSV 与 PNG 输出
├── scripts/
│   ├── deploy.sh             启动主部署 (IMU + 手柄 + RKNN)
│   ├── stop.sh               一键停止部署相关进程
│   ├── set_zero.sh           关节调零
│   └── feedback.sh           读取电机状态
├── rknn/                     RKNN 运行时 (头文件 + librknnrt.so)
└── src/
    ├── serial/               通用串口库
    ├── livelybot_msg/        电机/IMU 自定义消息
    ├── livelybot_serial/     电机 SDK (CAN-FD over UART, robot/canboard/canport/motor)
    ├── livelybot_bringup/    精简版: 仅 motor_set_zero + motor_feedback
    ├── yesense_imu/          Yesense IMU ROS 驱动
    ├── sim2real_msg/         仅保留 Joy.msg
    └── quadruped_deploy/     四足部署节点 (本框架的核心)
        ├── src/quadruped_deploy_node.cpp     PD 1kHz + RKNN 50Hz + FSM
        ├── config/htdw_4438.yaml             控制策略与 PD 参数
        ├── config/htdw_4438_hardware.yaml    12 电机硬件映射
        ├── config/joy.yaml                   手柄 axis/button 映射
        ├── policy/policy1.rknn                   策略 1 权重
        ├── policy/policy2.rknn                   策略 2 权重
        └── launch/{deploy,set_zero,feedback,joy_teleop}.launch
```

## 依赖

- ROS Noetic
- `ros-noetic-joy`、`ros-noetic-joy-teleop`
- `libserialport-dev`
- catkin tools (`catkin build`)
- 部署目标: Rockchip RK3588s (RKNN 推理)

## 快速使用

串口权限：
sudo chmod 666 /dev/ttyACM* /dev/ttyS7 /dev/input/js0

```bash
cd Quadruped_Sim2real
./build.sh                              # 编译
./scripts/deploy.sh                     # 启动部署（脚本会自动尝试设置设备权限）
./scripts/stop.sh                       # 一键停止部署相关进程
```

## 模型转换（PT -> ONNX -> RKNN）



工程已将模型转换逻辑封装在 `tools/model_convert/`，推荐使用一键脚本：

```bash
chmod +x tools/model_convert/convert_model.sh
./tools/model_convert/convert_model.sh
```

默认会依次转换两个策略，输入/输出如下：

- 策略 1: `policy1.pt` -> `policy1.onnx` -> `src/quadruped_deploy/policy/policy1.rknn`
- 策略 2: `policy2.pt` -> `policy2.onnx` -> `src/quadruped_deploy/policy/policy2.rknn`

常用参数示例：

```bash
./tools/model_convert/convert_model.sh \
      --pt1 ./policy1.pt \
      --pt2 ./policy2.pt \
      --onnx1 ./policy1.onnx \
      --onnx2 ./policy2.onnx \
      --rknn1 ./src/quadruped_deploy/policy/policy1.rknn \
      --rknn2 ./src/quadruped_deploy/policy/policy2.rknn \
      --num-single-obs 45 \
      --frame-stack 6 \
      --num-actions 12 \
      --target rk3588
```

可选参数：

- `--quantize --dataset ./dataset.txt`: 使用指定校准数据列表启用 RKNN 量化构建
- `--skip-verify`: 跳过 ONNX 校验
- 旧参数 `--pt` / `--onnx` / `--rknn` 仍可使用，分别作为策略 1 参数的别名

依赖说明（Python 环境）：

- PT -> ONNX: `torch`、`onnx`
- ONNX -> RKNN: `rknn-toolkit2`（与芯片/系统版本匹配）

## 电机误差图像 Debug

电机误差记录和图像输出工具已整理到 `tools/motor_error_debug/`：

```bash
python3 tools/motor_error_debug/record_motor_errors.py --duration 10
```

默认输出目录为 `tools/motor_error_debug/motor_error_logs/`，包含 `motor_errors.csv`、汇总误差图和每个关节的单独误差图。可通过 `--output-dir` 指定其它输出目录。

## 控制流

```
        +----------------+        +----------------+
  IMU ->| /imu/data       |       | /joy_msg        |<- 手柄
        +----------------+       +----------------+
                 \                       /
                  v                     v
            +------------------------------------+
            |   quadruped_deploy_node            |
            | (FSM: IDLE / STAND / RUN / SIT / ACTION / STAIR_ACTION) |
            | (PolicyFSM: policy1 / policy2)     |
            |   PD 1000Hz   |  RKNN 50Hz         |
            +------------------------------------+
                            |
                            v
                  livelybot_serial::robot
                            |
                            v
                       12 电机 (CAN-FD)
```

## 手柄按键

| 组合               | 动作                       |
| ----------------- | -------------------------- |
| LT+RT + Start     | 进入 STAND (起立)           |
| LT+RT + LB        | STAND <-> RUN；进入 RUN 时选择策略 1 |
| LT+RT + RB        | 进入 SIT (蹲下)             |
| LT+RT + A（RUN 静止时） | 向前跳跃；A 单键无效         |
| B（RUN 中）        | 策略 1 <-> 策略 2 切换      |
| X 单键（RUN 低速时）| 左前、右前腿依次完成逐关节上台阶循环 |
| Y 单键（RUN 低速时）| 前腿趴低失能，两条后腿同步绕上台阶 |
| Center            | 紧急停止 (回到 IDLE, 0 电流) |
| 左/右摇杆          | `/cmd_vel` (vx/vy/wz)      |

LT+RT 是 Start/LB/RB 和跳跃的安全锁。为保留起立安全流程，RUN 只能在 STAND
插值完成后进入：先按 `LT+RT+Start` 起立，等待站稳，再按 `LT+RT+LB` 进入 RUN。
每次从 STAND 进入 RUN 都选择策略 1；进入 RUN 后，单独按 B 即可在策略 1 和策略 2
之间切换，长按按键只触发一次。

## 四足跳跃动作

跳跃已通过 `actions/jump/enabled: true` 启用，只响应 `LT+RT+A` 的组合按下沿；单独按 A
不会触发。动作按 `平衡预蹲 -> 后腿 calf 先展开 60% -> 前腿参与发力、后腿完成蹬伸
-> 空中收腿 -> 缓冲落地 -> 恢复站姿` 串联执行。前腿预蹲保持中等 thigh 角度，防止前脚
支点过度后移；前腿蹬伸终点接近空中收腿角度，减少离地后的前翻反作用。后腿 thigh 仅
小幅后摆，主要由 calf 展开提供蹬地行程，以减少脚端横扫打滑。
动作只在 RUN 且速度指令、关节速度、站姿误差、机身倾角和角速度均低于
`actions/jump/` 阈值时启动。轨迹结束后会继续保持站姿等待落稳，随后恢复触发前的策略并
自动返回 RUN；超过 `finish_settle_timeout` 仍未完全稳定时，只要电机和 IMU 反馈有效也会
恢复 RUN，反馈失效则进入 SIT。Center 急停、`LT+RT+RB` 或电机反馈保护会中断动作。

动作角度、阶段时间和 PD 缩放位于 `src/quadruped_deploy/config/htdw_4438.yaml` 的
`actions/jump/`。这是固定时序的开环动作，没有触地检测；配置中的 `max_kp/max_kd`
只限制动作 PD 增益，不等同于电机扭矩保护。首次实机执行前应在悬空或保护架状态下验证，
并从较小的蹬伸幅度和 `thrust_kp_scale` 开始调整。

## 上楼梯动作组

机器人在 RUN 且关节与机身处于低速状态时，按 X 执行左前、右前腿循环；按 Y
让前腿趴低后同步绕起两条后腿。X/Y 没有先后状态依赖，每次完成都会恢复触发前的策略并将动作
状态清空。因此前腿没有成功跨上台阶时，可以停稳后再次按 X，也可以直接使用 A/B 或切换
STAND/SIT/IDLE，不需要先按 Y 解锁。前腿已在台阶上造成机身纵向倾斜时，停稳后仍可按 Y
收后腿，或者再次按 X 上第二级；启动保护会放宽纵向俯仰，但继续限制危险的侧向横滚。
X/Y 允许在保持前推摇杆、机器人低速向前蹭时触发。进入 `STAIR_ACTION` 后策略线程停止
提交目标，已在推理中的旧结果也会被丢弃，由动作 PD 独占电机目标；动作完成后才恢复策略。

X 前腿动作在抬起一条腿前，会先将同一对中的另一条腿 hip 向内收拢，配合另外两条腿
形成三点支撑。随后摆动腿执行
`calf 收起并锁住 -> hip 外展 90° -> thigh 大幅向上/向前送腿 -> 摆动 hip 回正 ->
对侧支撑 hip 回正 -> calf 单独慢速展开`。hip 外展、thigh 前送和两个 hip 回正期间，
calf 始终保持收腿角度，不会提前顶住台阶。两个 hip 全部回正后，calf 才用较长时间平滑
恢复默认角度；thigh 保持前送姿态，交给恢复后的运动策略接管。右腿的空中动作耗时为左腿
的 65%，能在左腿完成后更快跟上，但右腿 calf 仍保留完整的慢速落脚时间。

Y 使用固定动作控制，不再包含前腿匍匐。两条前腿先同时移动到
`hip=±0.30、thigh=1.40、calf=-2.68 rad` 的折叠低趴姿态，使机身降低并避免前腿竖直戳地；到位后
前腿 `kp/kd` 设为 0，后腿绕行期间不主动承重。随后两条后腿完全同步执行
`thigh 向后摆到 1.40 rad，同时收起 calf -> hip 外展 ±90° -> thigh 前送到 0.25 rad ->
hip 越过 0°内收 ±0.30 rad`。只有第一阶段的 thigh 后摆和 calf 收腿全部完成后，hip 才开始
外展，避免脚端直接横扫并踢到台阶立面。
两条后腿不再分先后，也不再使用右后腿加速倍率。后腿同步落上台阶后，四条腿在同一个
平滑关键帧中恢复默认站姿并回到 RUN；站起阶段会自动恢复前腿刚度。

摆动腿采用 `swing_kp_scale/swing_kd_scale`，普通承重腿采用
`support_kp_scale/support_kd_scale`；Y 的低趴前腿在后腿绕行阶段使用
`rear_front_prone_kp_scale/rear_front_prone_kd_scale`，当前均为 0。所有动作增益继续受
`max_kp/max_kd` 限制。Center、`LT+RT+RB` 或电机反馈保护会立即中断动作。

楼梯高度、踏面深度和足端接触情况无法由这套固定关节轨迹自动识别。所有角度、时长、
刚度及启动安全阈值位于 `actions/stair_step/`，首次实机测试必须使用保护架。
机械 hip 已确认允许 90°，因此 `hip_abduction` 使用 π/2（1.5708 rad），四个 hip 的
`joint_lower/joint_upper` 同步放宽到 ±1.60 rad，留下约 1.7° 软件余量。实机还需重点调整
`calf_tuck`、`rear_thigh_backward`、`front_thigh_forward/rear_thigh_forward`、
`rear_crouch_front_thigh/calf`、
`rear_front_prone_*_scale` 和 `calf_recover_duration`；确认足端落在踏面后再逐步提高刚度。

## 调零流程

1. 手动把机器人摆成 `motor_zero_angles` 对应的姿态；当前默认是 12 关节 URDF 角度 = `[0, 0.9, -1.8] × 4`
2. 关闭其它所有占用电机的节点
3. 运行 `./scripts/set_zero.sh`
4. 验证: 运行 `./scripts/feedback.sh`，所有 motor.position 应接近 0

## 修改/适配新四足

只需修改 `quadruped_deploy/config/`：

- `htdw_4438_hardware.yaml`: 电机数量/名称/CAN 拓扑
- `htdw_4438.yaml`: `direction` / `motor_zero_angles` / `default_angles` / `kp/kd` / 关节限位
- `policy/policy1.rknn` / `policy/policy2.rknn`: 替换两个策略；同时按需调整 `num_actions` / `num_obs`
- 必要时调整 `launch/deploy_htdw_4438.launch` 中的 IMU 串口名

其中：

- `motor_zero_angles` 表示“电机电气零位”在 URDF 坐标系下对应的角度，用于电机读数和命令的坐标换算。
- `default_angles` 表示“策略 action = 0”对应的目标姿态，可在不重新 set_zero 的情况下通过软件偏移单独调整。

控制器代码 `quadruped_deploy_node.cpp` 与机器人型号无关。

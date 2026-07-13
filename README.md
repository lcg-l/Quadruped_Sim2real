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
│   └── quadruped_jump.h      四足串联跳跃动作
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
            | (FSM: IDLE / STAND / RUN / SIT / ACTION) |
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
| A 单键（RUN 静止时）| 执行四足向前跳跃，稳定完成后返回 RUN |
| X（RUN 中）        | 策略 1 <-> 策略 2 切换      |
| Center            | 紧急停止 (回到 IDLE, 0 电流) |
| 左/右摇杆          | `/cmd_vel` (vx/vy/wz)      |

LT+RT 是 Start/LB/RB 状态切换的安全锁。为保留起立安全流程，RUN 只能在 STAND
插值完成后进入：先按 `LT+RT+Start` 起立，等待站稳，再按 `LT+RT+LB` 进入 RUN。
每次从 STAND 进入 RUN 都选择策略 1；进入 RUN 后，单独按 X 即可在策略 1 和策略 2
之间切换，长按 X 只触发一次。

## 四足跳跃动作

A 单键动作按 `前倾预蹲 -> 前腿向上伸展/后腿向后蹬伸 -> 空中收腿 -> 缓冲落地 -> 恢复站姿`
串联执行。预蹲和蹬伸均使用前后腿独立角度，使动作获得更大的向前冲量。
动作只在 RUN 且速度指令、关节速度、站姿误差、机身倾角和角速度均低于
`actions/jump/` 阈值时启动。轨迹结束后会继续保持站姿等待落稳，随后恢复触发前的策略并
自动返回 RUN；超过 `finish_settle_timeout` 仍未完全稳定时，只要电机和 IMU 反馈有效也会
恢复 RUN，反馈失效则进入 SIT。Center 急停、`LT+RT+RB` 或电机反馈保护会中断动作。

动作角度、阶段时间和 PD 缩放位于 `src/quadruped_deploy/config/htdw_4438.yaml` 的
`actions/jump/`。这是固定时序的开环动作，没有触地检测；配置中的 `max_kp/max_kd`
只限制动作 PD 增益，不等同于电机扭矩保护。首次实机执行前应在悬空或保护架状态下验证，
并从较小的蹬伸幅度和 `thrust_kp_scale` 开始调整。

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

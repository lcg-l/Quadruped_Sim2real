# FSM 状态机逻辑

本文档说明当前四足部署状态机。状态与事件定义位于 `src/quadruped_fsm/`，
`quadruped_deploy_node` 负责提供手柄、健康状态、策略就绪和动作完成信号。

![FSM 流程图](images/FSM流程图.png)

## 1. 主要流程

```text
IDLE -- LT+RT+START --> STAND_TRANSITION -- 插值完成 --> STAND -- 有移动指令 --> TROT
TROT -- LB --> ROLL_LEFT  -- 末帧已发送 --> TROT
TROT -- RB --> ROLL_RIGHT -- 末帧已发送 --> TROT
TROT -- LT+RT+方向面键 --> STAND_TRANSITION --> STAND --> FLIP --> STAND_TRANSITION
                                                             |-- 有移动指令 --> TROT
                                                             `-- 零指令 --> STAND -- 有移动指令 --> TROT
TROT -- 确认翻倒 --> GET_UP -- 确认直立 --> TROT
TROT -- LT+RT+LB --> HANDSTAND -- LT+RT+LB --> TROT
TROT -- LT+RT+RB --> INVERTED -- LT+RT+RB --> TROT
TROT -- BACK --> SIT_TRANSITION -- 插值完成 --> IDLE
任意带电状态 -- BACK --> SIT_TRANSITION -- 插值完成 --> IDLE
任意状态 -- Center/HOME 或硬件故障 --> FAULT_STOP
```

工程不再包含 `RUN` 状态。原 `LB` 切换 RUN 的入口已经删除，`LB` 和 `RB` 在
`TROT` 中分别请求左打滚和右打滚。

## 2. 状态

| 代码状态 | 对外名称 | 说明 |
| --- | --- | --- |
| `PRONE_DISABLED` | `IDLE` | 趴姿停机稳定态。 |
| `STANDING_UP` | `STAND_TRANSITION` | 普通起立、空翻准备或空翻恢复插值。 |
| `STAND_HOLD` | `STAND` | 普通起立或空翻恢复后等待首次有效移动指令，也用于空翻前保持标称站姿。 |
| `RL_ACTIVE` | `TROT` | 默认 locomotion 策略。 |
| `ROLL_LEFT_ACTIVE` | `ROLL_LEFT` | 左打滚 SuperMimic 有限动作。 |
| `ROLL_RIGHT_ACTIVE` | `ROLL_RIGHT` | 右打滚 SuperMimic 有限动作。 |
| `FLIP_ACTIVE` | `FLIP` | 方向空翻 Tracking 有限动作。 |
| `GET_UP_ACTIVE` | `GET_UP` | TROT 中确认翻倒后的恢复策略。 |
| `HANDSTAND_ACTIVE` | `HANDSTAND` | `LT+RT+LB` 进入或退出后腿支撑。 |
| `INVERTED_ACTIVE` | `INVERTED` | `LT+RT+RB` 进入或退出反向姿态策略。 |
| `LYING_DOWN` | `SIT_TRANSITION` | 正常趴下插值。 |
| `FAULT_STOP` | `FAULT_STOP` | 故障锁存态，拒绝普通恢复操作。 |

`PRONE_ENABLED`（`SIT`）仍保留为内部状态，但正常停止完成后进入 `IDLE`。

## 3. 打滚动作

左、右打滚策略位于 `robot/ri_4530/policy/rolls/`，RK3588 使用 RKNN/NPU，Orin 使用 ONNX/CPU。
普通策略输入为 5 帧、每帧 47 维的 oldest-first 历史 `[1,235]`。HANDSTAND 和 INVERTED
每帧增加 `return_progress`，输入为 `[1,240]`；退出组合键先触发 1.5 秒返回和 0.5 秒保持，
完成后再切回 TROT。所有策略输出均为 12 维动作。
动作期间速度命令固定为零，相位始终运行，周期为 6 秒。

只有同时满足以下条件时才允许从 `TROT` 进入打滚：

- 对应左右策略已加载，平台策略运行时和执行器许可门已开启；
- 手柄输入新鲜且摇杆中立；
- 电机反馈和 IMU 健康；
- 机器人连续 0.5 秒保持近水平、低角速度；
- 关节速度不超过 1 rad/s，且与标称姿态误差不超过 0.20 rad。

动作从训练时的初始关节角 `[0, 0.9, -1.8] × 4` 开始。策略循环按同步反馈推进。
最后一帧目标实际发送后立即回到 `TROT`。如果此时已经满足翻倒确认条件，下一次 FSM 更新会从
`TROT` 自动进入 `GET_UP`；没有翻倒则继续运行 TROT。部署严格要求 6 秒连续相位和全零速度命令；
进入动作后最多等待 7 秒发送末帧。末帧发送超时、策略许可丢失、目标发送失败或硬件健康失败都会进入 `FAULT_STOP`。

打滚中机器人会正常经过侧面和背面，因此通用的 TROT 跌倒检测不会把动作切换到 GET_UP。
打滚期间其他动作按键全部忽略。手柄流失联不会改写有限动作的完成路径，动作回到 `TROT` 后再由
失联门控进入受控趴下；`BACK` 立即中止动作并进入受控趴下，`Center/HOME` 立即走故障停止路径。

## 4. 空翻与姿态动作

普通启动完成起立插值后先停在 `STAND`，部署层以普通 PD 增益持续发送默认姿态，不启动零指令
TROT 策略。首次速度指令超过 locomotion 策略的移动阈值后切换到 `TROT` 并初始化策略历史；此门控
只作用于本次进入 TROT，之后即使指令重新归零也保持普通 TROT 行为。等待期间仍可正常停止，或在
满足对应门控时直接请求空翻、打滚、HANDSTAND 和 INVERTED。

`LT+RT+Y/B/X/A` 分别请求前、右、左、后空翻。请求从 `TROT` 开始，先插值到
`STAND`，满足中立摇杆、姿态、角速度、关节速度和关节位置条件后执行 Tracking 策略。
从请求被接受到空翻恢复完成期间，新的空翻、打滚、倒立和反向姿态按键全部忽略，不能改写方向或切换动作。
末帧成功发送后，机器人未翻倒时平滑回默认站姿。恢复轨迹本身不增加固定等待：若此时已有超过
locomotion 策略移动阈值的方向指令，则在轨迹完成的同一状态更新中恢复 `TROT`；若摇杆仍为零，
则保持标称站姿，首次有效方向指令到来时立即接管。该门控只作用于空翻后的第一次 TROT 接管，接管
后松开摇杆仍按普通 TROT 行为处理；站姿下也仍可直接请求下一次空翻、打滚、倒立或反向姿态动作。
已经翻倒时直接进入 `GET_UP`；准备或恢复插值阶段确认翻倒时也采用相同路径，不会尝试从侧躺或
仰躺姿态继续执行蹲下插值。

`LT+RT+LB` 切换 `HANDSTAND`，`LT+RT+RB` 切换 `INVERTED`。这两个组合键优先于普通
`LB`/`RB`，因此不会误触发打滚。两者都是持续运行策略，不设置动作完成条件；进入后只接受各自的
组合键切回 `TROT`，其他动作按键全部忽略。手柄流失联时直接进入受控趴下；对应策略许可或运行时
丢失时进入 `FAULT_STOP`。进入条件与打滚共用稳定站姿门控。

`GET_UP` 不是手柄可直接启动的动作，只能由 `TROT` 中持续确认的翻倒状态自动触发。确认机器人
重新直立后回到 `TROT`；执行期间忽略所有动作切换按键。投影重力以直立 `z=-1`、侧躺 `z≈0`、
仰躺 `z=+1` 为约定，默认在 `z>=-0.20` 持续 0.20 秒后确认翻倒，因此侧躺和仰躺都会触发。

## 5. 停止与故障

`BACK` 是所有带电状态都可用的正常停止：立即中止当前策略或有限动作并转入 `SIT_TRANSITION`，
插值到趴姿后调用硬件 `stopAndFlush` 并进入 `IDLE`。执行许可、电机反馈或 IMU 已经失效时，
无法继续受控插值，会升级为 `FAULT_STOP`。

`Center/HOME` 是故障急停，从任意状态立即进入 `FAULT_STOP` 并调用硬件停止接口，不执行姿态插值。
电机反馈、IMU、执行许可、目标发送、策略推理或同步反馈异常也会锁存 `FAULT_STOP`。普通按键不能
解除故障，必须人工检查并重新启动。

## 6. 手柄事件

| 优先级 | 输入 | 事件 | 有效语义 |
| --- | --- | --- | --- |
| 1 | `Center/HOME` | `EMERGENCY_STOP` | 故障停止。 |
| 2 | `BACK` 上升沿 | `NORMAL_STOP_REQUEST` | 正常趴下并停机。 |
| 3 | `LT+RT+START` | `START_REQUEST` | `IDLE` 中站起进入 `STAND`，等待首次移动指令进入 `TROT`。 |
| 4 | `LT+RT+LB` | `HANDSTAND_TOGGLE` | 切换后腿支撑。 |
| 5 | `LB` | `LB_REQUEST` | `TROT` 中执行左打滚。 |
| 6 | `LT+RT+RB` | `INVERTED_TOGGLE` | 切换反向姿态。 |
| 7 | `RB` | `RB_REQUEST` | `TROT` 中执行右打滚。 |
| 8 | `LT+RT+A/B/X/Y` | 方向空翻事件 | 请求后／右／左／前空翻。 |

模式键均需释放后才能再次触发。面键要求新按下且同一帧只能有一个面键有效。
除 `HANDSTAND` 和 `INVERTED` 接受各自退出组合键外，动作状态不接受动作切换事件；`BACK`、
`Center/HOME` 和硬件故障事件始终具有更高优先级。

## 7. 部署层协作

FSM 不直接访问 ROS、硬件或策略运行时。`generation` 用于丢弃状态切换前的陈旧结果；
`reset_policy_context` 清空策略历史；`request_stop` 要求部署层停止并刷新硬件命令。
`TROT`、`ROLL_LEFT`、`ROLL_RIGHT`、`GET_UP`、`HANDSTAND` 和 `INVERTED` 使用关节策略目标，
`FLIP` 使用独立 Tracking 目标，过渡态使用姿态插值目标。指令驱动的 `STAND` 由 1 kHz PD 循环
持续发送默认姿态，不运行零指令 TROT；首次有效移动指令使 FSM 切换代际并重新初始化策略历史。

## 8. 实现索引

- 状态与输入输出：`src/quadruped_fsm/include/quadruped_fsm/fsm_types.h`
- 状态转移：`src/quadruped_fsm/src/control_state_machine.cpp`
- 手柄解释：`src/quadruped_fsm/src/joystick_interpreter.cpp`
- 部署协调：`src/quadruped_deploy/src/quadruped_deploy_node.cpp`

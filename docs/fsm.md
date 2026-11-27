# FSM 状态机逻辑

本文档是当前四足机器人部署系统有限状态机（FSM）的统一说明。状态枚举和转移实现位于
`src/quadruped_fsm/`，部署节点负责把手柄、健康监控、策略就绪状态和动作完成信号交给 FSM，
并消费 FSM 输出的姿态插值、策略门控和停止请求。

其他文档只保留与自身主题直接相关的安全或部署提示；所有状态定义、按键语义和转移规则以本文档为准。

## 1. 流程图

![FSM 流程图](images/FSM流程图.png)

图中展示了 FSM 的目标操作结构：`IDLE` 和 `RUN` 是两个主要稳定态，`STAND`、`SIT`、`FLIP`
以及三个自定义动作是围绕 `RUN` 的动作或过渡流程；`HOME` 从任意状态进入不可恢复的
`FAULT_STOP` 流程。

当前代码对图中的三个自定义动作采用插桩策略。组合键会被识别，但不会真正进入自定义动作状态，
而是保持在 `RUN`，不改变状态 generation，也不清空 locomotion 策略上下文。动作执行器补上后，
可在不改变输入协议的情况下接入对应状态和完成事件。

## 2. 状态分层

### 2.1 稳定态

| 代码状态 | 对外名称 | 说明 |
| --- | --- | --- |
| `PRONE_DISABLED` | `IDLE` | 机器人处于趴姿，电机目标循环不再持续发送控制目标；是启动和正常停机后的稳定态。 |
| `RL_ACTIVE` | `TROT` | 站起完成后的默认 locomotion/RL 策略。 |
| `RUN_ACTIVE` | `RUN` | 由 `LB` 在 `TROT` / `RUN` 间切换的另一 locomotion/RL 策略。 |
| `FAULT_STOP` | `FAULT_STOP` | 故障锁存态，拒绝普通按键和恢复操作；停止输出已经执行或正在重复确认。 |

### 2.2 过渡态和动作态

| 代码状态 | 对外名称 | 说明 |
| --- | --- | --- |
| `STANDING_UP` | `STAND_TRANSITION` | 普通起立后进入 `TROT`；空翻前过渡到 `STAND`。 |
| `STAND_HOLD` | `STAND` | 空翻前保持标称站姿并等待起翻条件。 |
| `LYING_DOWN` | `SIT_TRANSITION` | 正常收尾、手柄掉线或运行许可丢失时插值到趴姿。完成后通常进入 `IDLE`。 |
| `FLIP_ACTIVE` | `FLIP` | 按方向执行 Tracking 动作帧；末帧成功发送后平滑回默认站姿，再恢复空翻前步态，执行中不接受新的动作。 |
| `HANDSTAND_ACTIVE` | `HANDSTAND` | HIM 后腿支撑直立；第二次触发直接切回原 `TROT` 或 `RUN`。启用默认值由机器人配置和后端决定。 |
| `FAULT_SITTING` | `FAULT_SIT` | `HOME` 触发后，在安全条件满足时执行一次受控趴下。完成后进入锁存的 `FAULT_STOP`。 |

`PRONE_ENABLED`（名称 `SIT`）仅保留在枚举和部署分支中，正常趴下完成后进入 `IDLE`。

## 3. 正常运行流程

### 3.1 启动并进入 RUN

```text
IDLE -- LT + RT + START --> STAND_TRANSITION -- 插值完成 --> RUN
```

`START` 在 `IDLE` 中表示开始站立。接受请求前必须满足：

- 电机反馈健康；
- IMU 健康，若配置要求则必须通过 IMU gate；
- 执行器许可开启；
- 手柄数据满足配置的新鲜度要求；
- locomotion 策略和运行时已就绪（`run_permitted`）。

站起动作完成后不再停留在 `STAND` 保持态，而是直接允许 RL 策略运行。若站起过程中
`run_permitted` 丢失，FSM 会中止进入 RUN 的计划，转为受控趴下，完成后回到 `IDLE`。

### 3.2 FLIP

```text
TROT/RUN -- 方向键请求 --> STAND_TRANSITION --> STAND -- 起翻条件满足 --> FLIP
FLIP -- 动作末帧成功发送 --> STAND_TRANSITION -- 插值完成 --> 原 TROT/RUN
```

`LT+RT+Y/B/X/A` 分别请求前／右／左／后空翻。部署先检查对应策略与运行时许可。正常部署默认允许请求新 ONNX 方向，但启动时不会自动空翻；可用 `onnx_flips_enabled:=false` 关闭这些方向，前空翻另可用 `front_flip_enabled:=false` 禁用。
从步态或站立请求时要求新鲜反馈、近水平低速且摇杆中立；翻倒优先走原恢复逻辑。请求 5 s 内有效；站立过渡使用该型号已有的 `stand_duration`，已在 `STAND` 则不重复插值。准备时失去安全姿态则停止，不转入空翻。
起翻和从 `STAND` 回步态时要求新鲜反馈、摇杆中立、投影重力 Z ≤ −0.94、机身角速度模长与所有关节速度绝对值 ≤ 1 rad/s、关节与标称站姿误差 ≤ 0.20 rad。

执行中逐帧核对后端发送，漏帧或超过两个策略周期（50 Hz 下 40 ms）仍未发出下一帧则故障停止。每个方向严格执行配置中的 `frame_count` 个动作帧，并要求与 ONNX 的 `source_motion_frames` 元数据一致，不再使用额外执行帧。动作末帧首次成功交给电机后，FSM 进入与 `IDLE -> STAND` 相同的 1 kHz 平滑插值路径，目标为默认站姿并沿用相同的三次平滑曲线与站立 Kp/Kd；恢复时长取共享 `stand_duration` 的 20%，即比普通站起缩短 80%。插值完成后不进入站姿保持，立即切回空翻请求前记录的 `TROT` 或 `RUN`。恢复插值期间若确认机器人翻倒，则立即进入故障停止。

空翻执行期间：

- 其他面键和模式键不会启动新的动作；
- `BACK` 或手柄掉线记录空翻完成后的正常停止请求；
- 参考超时、Tracking 许可撤回、`HOME` 或真实硬件故障进入故障停止。

### 3.3 自定义动作插桩

图中预留了三个动作入口：

| 组合键 | 图中动作 | 当前版本行为 |
| --- | --- | --- |
| `LT + RT + LB` | 自定义动作 1 | 启用 `HANDSTAND` 时保留、不触发；未启用时沿用原 `LB` 步态切换。 |
| `LT + RT + RB` | 自定义动作 2 | 在 `RUN` 中忽略动作切换，保持 `RUN`。 |
| `LT + RT + START` | 自定义动作 3 | 在 `RUN` 中忽略动作切换，保持 `RUN`。 |

当前实现不会为了占位而进入一个没有控制器和完成信号的动作态，因为这可能导致电机目标来源
不明确或造成策略输出中断。部署节点会对这些请求输出节流告警。后续动作实现应补充动作控制器、
完成/超时信号、是否允许取消以及失败后的安全路径。

## 4. 正常停止流程

`BACK` 是正常使用过程中的停止运行按钮，不是急停：

```text
RUN -- BACK --> SIT_TRANSITION -- 插值完成 --> IDLE -- stop_and_flush --> 停止
```

实际代码在 `SIT_TRANSITION` 完成沿执行 `request_stop`，部署层随后调用 `stopAndFlush`。这样可以
先用姿态插值降低站立状态直接断电造成的机械冲击。

`BACK` 的边界行为如下：

- 在 `IDLE` 中不产生新的停止动作；
- 在 `STAND_TRANSITION` 中转为趴下并随后停机；
- 在 `RUN` 中转为趴下并随后停机；
- 在空翻执行中记录 `sit_after_flip`，等待空翻完成后再趴下停机；
- 如果正常趴下所需的电机、IMU 或执行许可条件已经失效，则直接进入 `FAULT_STOP`。

手柄流丢失且启用了 `sit_on_joystick_loss` 时，系统采用与 `BACK` 类似的受控收尾路径：
完成必要的动作后趴下并进入 `IDLE`。

## 5. HOME 与故障停止

`HOME`（部署消息中的 `center` 或兼容的 `r` 字段）是最高优先级的操作员急停输入。它与
`BACK` 的语义不同：HOME 触发后不允许回到 `IDLE` 或恢复运行，最终必须进入锁存的
`FAULT_STOP`。

### 5.1 受控故障趴下

如果 HOME 触发时满足以下条件，FSM 先进入 `FAULT_SITTING`：

- 电机反馈健康；
- IMU 健康；
- 执行器许可仍然开启；
- 机器人姿态接近可控的直立状态；
- 角速度低于安全阈值；
- 当前不在空翻执行中。

`FAULT_SITTING` 期间只允许继续执行有限的趴下插值，不接受任何恢复或模式切换请求。安全监控
每个周期重新检查条件；条件恶化时立即转入 `FAULT_STOP`。趴下插值完成后也必然转入
`FAULT_STOP`，不会进入普通 `IDLE`。

### 5.2 立即故障停止

以下情况不尝试执行故障趴下，而是直接进入 `FAULT_STOP`：

- 电机反馈、IMU 或执行器许可已经失效；
- 姿态或角速度不满足受控趴下条件；
- 正在执行空翻；
- 发生硬件故障、目标发送失败、策略推理失败或同步反馈超时；
- `stopAndFlush` 未能确认停止。

进入 `FAULT_STOP` 后，部署层会清零速度命令、清理策略上下文、取消姿态插值并调用硬件停止接口。
普通按键，包括 `START`、`LB`、`RB` 和 `BACK`，都不能解除故障锁存；需要人工检查和重新启动。

## 后腿支撑（HANDSTAND）

当前 `ri_4530` 使用 `./scripts/deploy.sh cpu` 启动时默认加载 `HANDSTAND` 模型，但不会自动进入该状态。
可加 `handstand_enabled:=false` 手动关闭。默认值 `auto` 仅在 CPU 后端采用机器人配置中的开关；
NPU 默认关闭，且不支持显式启用。开启时要求所选机器人提供 `policy/handstand/{config.yaml,policy.onnx}`。
机器人已进入 `TROT` 或 `RUN` 时，**先按住 LT，再按 LB**（不按 RT）进入后腿支撑。进入要求连续 0.5 s 的新鲜反馈、近水平且低角速度的机身、靠近标称站姿的低速关节及中立摇杆。
松开 LB 后再次按下，若原策略可用且没有触发保护，直接切回原 `TROT` 或 `RUN`，不等待姿态恢复；长按不重复触发。原策略不可用则走原有停机流程。
进入和退出均重置策略历史，交接期间短暂保持上一有效关节目标；目标更新超时或确认翻倒按故障停止，`HOME/Center`、`BACK` 与硬件故障优先。
手柄掉线或策略许可丢失时不继续直立；能受控趴下时走停止流程，否则锁存故障并停止输出。

此模型是 RI4438 HIM 后腿支撑策略。进入后，左摇杆纵轴控制水平前后速度（限幅 ±0.4 m/s、绝对值不超过 0.1 m/s 时置零），右摇杆横轴控制绕世界竖轴转速（限幅 ±0.5 rad/s），不接受横移指令。指令沿用部署层的手柄滤波和超时处理，不加入训练时的随机重采样。
相位周期 0.5 s，不随速度归零而停止。输入为 50 Hz 的六帧 53 维观测（当前帧在前），输出为 12 个裁剪动作。仍使用设备配置的关节限位、PD 和主机限矩。
旧 235 维观测记录格式不记录该状态的 318 维输入。**直接切回步态仅交还控制权，不执行落地动作，在后腿支撑时切换有跌倒风险**；不要将切换当成紧急停止。
首次操作必须确保机器人型号/关节方向/零位和 IMU 坐标已复核，使用防跌落保护，备好独立断电急停，切换时保持摇杆中立。不要用手扶通电机身或腿。

## 6. 手柄事件与优先级

输入解释器每帧最多产生一个离散事件，触发条件按下表区分。

| 优先级 | 输入 | 事件 | 说明 |
| --- | --- | --- | --- |
| 1 | `HOME/Center` | `EMERGENCY_STOP` | 电平急停，优先于其他按钮；目标是 `FAULT_STOP`。 |
| 2 | `BACK` 上升沿 | `NORMAL_STOP_REQUEST` | 正常趴下收尾；不要求 LT/RT。 |
| 3 | `LT+RT+START` | `START_REQUEST` | `IDLE` 中站立；`RUN` 中为自定义动作 3 插桩。 |
| 4 | `LT+RT+RB` | `RB_REQUEST` | `RUN` 中为自定义动作 2 插桩。 |
| 5 | `LT+LB`（不按 RT） / `LB` | `HANDSTAND_TOGGLE` / `LB_REQUEST` | 进入或退出后腿支撑 / 切换 `TROT` 与 `RUN`，或从 `STAND` 回原步态。 |
| 6 | `LT+RT+A/B/X/Y` | 方向空翻事件 | 从 `STAND`、`TROT` 或 `RUN` 请求对应 FLIP。 |

`START`、`RB` 和 `LB` 都要求释放后才能再次触发，防止长按跨越状态边界时重复解释为新的动作。
四个面键要求新按下且只能有一个面键有效；多个面键同时按下不会启动空翻。HOME 可在重连首帧
立即触发，且不需要 LT/RT。

## 7. 输出和部署层协作

FSM 不直接访问 ROS、硬件或策略 runner，只产生状态和动作请求：

- `start_pose_interpolation` 与 `pose_target` 请求站立或趴下插值；
- `accept_policy_action` 在 `TROT`、`RUN`、`GET_UP` 和 `HANDSTAND` 为真；
- `flip_motion` 和 `flip_motion_running` 控制方向空翻 runner；
- `reset_policy_context` 使 RL 历史和上一动作失效；
- `request_stop` 要求部署层清理命令、取消插值并调用 `stopAndFlush`；
- `generation` 用来丢弃过期的策略和动作线程结果。

部署层的控制循环对 `FAULT_SITTING`、`STAND_TRANSITION` 和 `SIT_TRANSITION` 使用姿态插值目标，
对 `TROT`、`RUN`、`GET_UP` 和 `HANDSTAND` 使用对应的关节策略目标，对 `FLIP` 使用独立 Flip Tracking 目标。`IDLE` 和
`FAULT_STOP` 不持续排入普通电机目标。

## 8. 实现索引

- 状态、事件、输入输出结构：[fsm_types.h](../src/quadruped_fsm/include/quadruped_fsm/fsm_types.h)
- 状态转移：[control_state_machine.cpp](../src/quadruped_fsm/src/control_state_machine.cpp)
- 手柄事件解释：[joystick_interpreter.cpp](../src/quadruped_fsm/src/joystick_interpreter.cpp)
- 部署层输入和输出消费：[quadruped_deploy_node.cpp](../src/quadruped_deploy/src/quadruped_deploy_node.cpp)
- FSM 单元测试：[control_state_machine_test.cpp](../src/quadruped_fsm/test/control_state_machine_test.cpp)
- 部署集成测试：[deploy_fsm_integration_test.cpp](../src/quadruped_deploy/test/deploy_fsm_integration_test.cpp)


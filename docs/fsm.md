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
| `RL_ACTIVE` | `RUN` | locomotion/RL 策略接受输入并生成关节目标；是站起完成后的主要运行稳定态。 |
| `FAULT_STOP` | `FAULT_STOP` | 故障锁存态，拒绝普通按键和恢复操作；停止输出已经执行或正在重复确认。 |

### 2.2 过渡态和动作态

| 代码状态 | 对外名称 | 说明 |
| --- | --- | --- |
| `STANDING_UP` | `STAND_TRANSITION` | 从趴姿插值到站姿。插值完成后直接进入 `RUN`。 |
| `LYING_DOWN` | `SIT_TRANSITION` | 正常收尾、手柄掉线或运行许可丢失时插值到趴姿。完成后通常进入 `IDLE`。 |
| `FLIP_ACTIVE` | `FLIP` | 执行一次方向空翻。空翻完成后回到 `RUN`；空翻过程中不能接受普通模式切换。 |
| `FAULT_SITTING` | `FAULT_SIT` | `HOME` 触发后，在安全条件满足时执行一次受控趴下。完成后进入锁存的 `FAULT_STOP`。 |

`PRONE_ENABLED`（名称 `SIT`）和 `STAND_HOLD`（名称 `STAND`）仍保留在枚举和部署防御分支中，
主要用于兼容已有数值状态和历史调用。当前正常流程不会进入这两个稳定保持态：站起完成直接进入
`RUN`，正常趴下完成后进入 `IDLE`。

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
RUN -- LT + RT + Y --> FLIP（前空翻） -- 完成 --> RUN
RUN -- LT + RT + X --> FLIP（左空翻） -- 完成 --> RUN
RUN -- LT + RT + B --> FLIP（右空翻） -- 完成 --> RUN
RUN -- LT + RT + A --> FLIP（后空翻） -- 完成 --> RUN
```

FLIP 是单层动作流程，不需要先进入空翻准备态。部署层在 FSM 接受请求前还会检查对应方向
策略、参考轨迹、运行时、机器人姿态和角速度是否满足要求。FSM 进入 `FLIP_ACTIVE` 后，
`flip_finished` 信号使其回到 `RUN`。

空翻执行期间：

- 其他面键和模式键不会启动新的动作；
- `BACK` 不会立即切断空翻，而是记录着陆后的正常收尾请求；
- 手柄掉线或 locomotion 运行许可丢失时，优先完成当前空翻，再转入趴下流程；
- `HOME` 和真实硬件故障仍然拥有更高优先级。

### 3.3 自定义动作插桩

图中预留了三个动作入口：

| 组合键 | 图中动作 | 当前版本行为 |
| --- | --- | --- |
| `LT + RT + LB` | 自定义动作 1 | 在 `RUN` 中忽略动作切换，保持 `RUN`。 |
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

## 6. 手柄事件与优先级

输入解释器每个输入帧最多产生一个离散事件。除 HOME 外，所有模式组合都要求 `LT` 和 `RT`
同时按下。

| 优先级 | 输入 | 事件 | 说明 |
| --- | --- | --- | --- |
| 1 | `HOME/Center` | `EMERGENCY_STOP` | 电平急停，优先于其他按钮；目标是 `FAULT_STOP`。 |
| 2 | `BACK` 上升沿 | `NORMAL_STOP_REQUEST` | 正常趴下收尾；不要求 LT/RT。 |
| 3 | `LT+RT+START` | `START_REQUEST` | `IDLE` 中站立；`RUN` 中为自定义动作 3 插桩。 |
| 4 | `LT+RT+RB` | `RB_REQUEST` | `RUN` 中为自定义动作 2 插桩。 |
| 5 | `LT+RT+LB` | `LB_REQUEST` | `RUN` 中为自定义动作 1 插桩。 |
| 6 | `LT+RT+A/B/X/Y` | 方向空翻事件 | 仅在 `RUN` 中启动对应 FLIP。 |

`START`、`RB` 和 `LB` 都要求释放后才能再次触发，防止长按跨越状态边界时重复解释为新的动作。
四个面键要求新按下且只能有一个面键有效；多个面键同时按下不会启动空翻。HOME 可在重连首帧
立即触发，且不需要 LT/RT。

## 7. 输出和部署层协作

FSM 不直接访问 ROS、硬件或策略 runner，只产生状态和动作请求：

- `start_pose_interpolation` 与 `pose_target` 请求站立或趴下插值；
- `accept_policy_action` 只在 `RUN` 为真；
- `flip_motion` 和 `flip_motion_running` 控制方向空翻 runner；
- `reset_policy_context` 使 RL 历史和上一动作失效；
- `request_stop` 要求部署层清理命令、取消插值并调用 `stopAndFlush`；
- `generation` 用来丢弃过期的策略和动作线程结果。

部署层的控制循环对 `FAULT_SITTING`、`STAND_TRANSITION` 和 `SIT_TRANSITION` 使用姿态插值目标，
对 `RUN` 使用 locomotion 策略目标，对 `FLIP` 使用独立 Flip Tracking 目标。`IDLE` 和
`FAULT_STOP` 不持续排入普通电机目标。

## 8. 实现索引

- 状态、事件、输入输出结构：[fsm_types.h](../src/quadruped_fsm/include/quadruped_fsm/fsm_types.h)
- 状态转移：[control_state_machine.cpp](../src/quadruped_fsm/src/control_state_machine.cpp)
- 手柄事件解释：[joystick_interpreter.cpp](../src/quadruped_fsm/src/joystick_interpreter.cpp)
- 部署层输入和输出消费：[quadruped_deploy_node.cpp](../src/quadruped_deploy/src/quadruped_deploy_node.cpp)
- FSM 单元测试：[control_state_machine_test.cpp](../src/quadruped_fsm/test/control_state_machine_test.cpp)
- 部署集成测试：[deploy_fsm_integration_test.cpp](../src/quadruped_deploy/test/deploy_fsm_integration_test.cpp)


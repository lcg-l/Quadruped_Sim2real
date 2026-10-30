# 系统架构

## 1. 系统定位

本项目是面向 RI-4530/RI-5036 四足机器人的 ROS 2 Humble sim-to-real 部署工作区。高层入口是 `quadruped_deploy_node`，它负责状态机、手柄与速度命令、IMU 和电机反馈同步、策略推理、动作限幅以及停止和故障处理。

当前代码不包含训练流程。训练或导出的模型以 ONNX、RKNN 和参考数据工件的形式放入对应机器人目录。

## 2. 目录与包职责

| 路径 | 职责 |
| --- | --- |
| `config/` | 所有机器人共享的设备、关节、安全和手柄配置 |
| `robot/<robot>/hardware/` | 电机类型、CAN 拓扑、PD 参数 |
| `robot/<robot>/software/` | 零位、坐姿、关节限位和循环频率 |
| `robot/<robot>/policy/locomotion/` | HIM/RUN profile 和模型 |
| `robot/<robot>/policy/flips/` | Flip Tracking profile、模型和参考数据 |
| `src/quadruped_deploy/` | 主部署节点、launch、手柄适配和观测日志 |
| `src/quadruped_fsm/` | 与 ROS/硬件无关的状态机和姿态插值 |
| `src/quadruped_policy/` | 47 维观测、历史拼接、HIM CPU ONNX/NPU RKNN runner |
| `src/quadruped_flip_policy/` | Flip 69 维观测和独立 RKNN runner |
| `src/livelybot_serial/` | UART、CAN board/port/motor 和电机反馈 |
| `src/livelybot_bringup/` | 电机反馈和调零工具 |
| `src/yesense_imu/` | Yesense IMU 驱动 |
| `src/rknn_runtime/` | 统一 RKNN 头文件和 `librknnrt.so` |
| `tools/model_convert/` | locomotion 和 Flip 模型检查与转换 |
| `tools/debug/` | 观测日志和电机问题调试工具 |

## 3. 运行链路

```text
Yesense IMU ─────┐
                 ├─> quadruped_deploy_node ──> RobotBackend ──> UART/CAN ──> 12 个电机
手柄适配器 ──────┤             │                     ▲
/cmd_vel ────────┘             ├─> HIM/RUN CPU/NPU    │
                               ├─> Flip RKNN         │
                               └─> 安全监视           └─ 电机反馈
```

主部署 launch 会启动手柄适配器、Yesense 节点和部署节点，并将共享配置与选定机器人目录合并成 ROS 参数。

## 4. 控制循环

- 电机目标循环：默认 `1000 Hz`。
- HIM/RUN 策略循环：默认 `50 Hz`。
- Flip Tracking 循环：默认 `50 Hz`。
- 安全监视循环：默认 `50 Hz`。
- 站立和趴下姿态插值：默认各 `3 s`。

实际参数以 `robot/<robot>/software/config.yaml` 和共享安全配置为准。

## 5. FSM 操作流

```text
IDLE
  └─ LT + RT + Start -> STAND_TRANSITION -> STAND
       └─ LT + RT + LB -> RUN
            └─ LT + RT + LB -> FLIP 准备态
                 └─ LT + RT + A -> Flip Tracking -> FLIP
            └─ LT + RT + RB -> SIT_TRANSITION -> SIT
Back 或 Center -> stop_and_flush -> IDLE
```

只有在设备健康、IMU 健康、策略工件可加载且执行器/RL gate 通过时，模式请求才会进入带策略的状态。停止、故障和反馈超时拥有更高优先级。

## 6. 策略接口

HIM/RUN 使用单帧 47 维观测，拼接 6 帧得到 `[1,282]` 输入，网络输出为 `[1,12]` 动作。关节顺序固定为 `FL、FR、RL、RR`，每条腿为 `hip、thigh、calf`。

Flip Tracking 是独立策略，输入为 `[1,69]`，输出为 `[1,12]`，参考 CSV 包含 131 帧，运行频率为 `50 Hz`。它不复用 HIM/RUN 的 282 维输入合同。

## 7. 策略运行时

策略包支持两种显式后端：CPU 通过 ONNX Runtime 加载 `policy.onnx`，NPU 通过
`rknn_runtime` 加载 `policy.rknn`。源码入口使用 `./scripts/deploy.sh cpu` 或
`./scripts/deploy.sh npu` 选择；启动脚本要求显式提供后端，不设置默认值。

NPU 后端通过 `rknn_runtime` 使用 RKNN C API：

```cmake
find_package(rknn_runtime REQUIRED)
ament_target_dependencies(my_target rknn_runtime)
```

不要从 `quadruped_policy` 或其他策略包目录引用私有 RKNN 路径。当前仓库提供的
RKNN 运行库面向 RK3588/aarch64；CPU 后端通过工作区的 `onnx_runtime` ROS 包提供
ONNX Runtime C++ API 和运行库。

后端选择的作用范围需要明确区分：`./scripts/deploy.sh cpu|npu` 只选择
`quadruped_policy` 的 locomotion/HIM/RUN runner。`quadruped_flip_policy` 是独立包，当前
只支持 RKNN，FLIP 使用的方向模型仍为 `backflip.rknn`、`frontflip.rknn`、`leftflip.rknn`
和 `rightflip.rknn`。因此 CPU 启动模式实际是“RL 使用 CPU、FLIP 仍使用 NPU”，不是整套
策略都切换到 CPU。IMU 由 `yesense_imu` 独立节点采集，也不属于 CPU/NPU 推理后端。

控制线程和策略线程相互独立：电机目标循环默认 `1000 Hz`，locomotion 和 FLIP 策略循环
默认 `50 Hz`。CPU locomotion 在 50 Hz 下每周期预算约为 `20 ms`；推理超过该预算时，
RL 目标更新可能变慢并表现为行走抖动，但这不能单独证明 IMU 驱动掉帧。应分别检查
`[Timing]` 中的 `max_inference_ms`、`max_policy_period_ms`、`max_imu_age_ms`，以及
`/imu/data` 的实际发布频率。

## 8. 当前边界

当前架构不再包含旧的 ROS 1 迁移脚本、独立 IMU 校准节点、旧 Stage_Wise 播放器、旧模型 golden 工具或旧 `policy/` 根目录。相关历史只用于追溯，不能作为当前命令依据。

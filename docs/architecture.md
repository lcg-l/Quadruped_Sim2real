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
| `robot/<robot>/policy/locomotion/` | TROT、起身和姿态类 SuperMimic profile 与模型 |
| `robot/<robot>/policy/rolls/` | 左右打滚 SuperMimic profile 和 CPU ONNX 模型 |
| `robot/<robot>/policy/flips/` | Flip Tracking profile、模型和参考数据 |
| `src/quadruped_deploy/` | 主部署节点、launch、手柄适配和观测日志 |
| `src/quadruped_fsm/` | 与 ROS/硬件无关的状态机和姿态插值 |
| `src/quadruped_policy/` | 47 维观测、历史拼接、SuperMimic CPU ONNX/NPU RKNN runner |
| `src/quadruped_flip_policy/` | Flip 69 维观测和 ONNX/RKNN runner |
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
/cmd_vel ────────┘             ├─> SuperMimic CPU/NPU    │
                               ├─> Roll ONNX CPU          │
                               ├─> Flip ONNX              │
                               └─> 安全监视           └─ 电机反馈
```

主部署 launch 会启动手柄适配器、Yesense 节点和部署节点，并将共享配置与选定机器人目录合并成 ROS 参数。

## 4. 控制循环

- 电机目标循环：默认 `1000 Hz`。
- SuperMimic 策略循环：默认 `50 Hz`。
- Flip Tracking 循环：默认 `50 Hz`。
- 安全监视循环：默认 `50 Hz`。
- 站立和趴下姿态插值：默认各 `3 s`。

实际参数以 `robot/<robot>/software/config.yaml` 和共享安全配置为准。

## 5. FSM

状态定义、流程图、手柄语义、故障路径和部署层协作见 [FSM 状态机逻辑](fsm.md)。
本架构文档只描述 FSM 所处的系统边界：`quadruped_fsm` 不直接访问 ROS、硬件或策略 runner，
由 `quadruped_deploy_node` 提供健康/就绪输入并消费状态输出。

## 6. 策略接口

TROT、起身与打滚 SuperMimic 使用单帧 47 维观测，按 oldest-first 拼接 5 帧得到
`[1,235]` 输入。HANDSTAND 与 INVERTED 在相同 47 维本体观测后增加 `return_progress`，使用
5 帧 `[1,240]` 输入；平衡阶段该值为 0，退出阶段在 75 个成功推理步内递增到 1，再保持 25 步。
所有模型输出均为 `[1,12]` 动作。关节顺序固定为 `FL、FR、RL、RR`，每条腿为
`hip、thigh、calf`。RK3588 加载 RKNN，Orin 加载 ONNX。

Flip Tracking 是独立策略，输入为 `[1,69]`，输出为 `[1,12]`，后空翻当前参考 CSV 包含 121 帧，运行频率为 `50 Hz`。它不复用 SuperMimic 的 235 维输入合同。

## 7. 策略运行时

策略包提供 RKNN/NPU、ONNX Runtime CPU 和 ONNX Runtime CUDA GPU 后端。`scripts/platform.sh` 根据设备树/内核识别 RK3588 或 Orin：RK3588 的视觉和无视觉策略均走 NPU；Orin 的无视觉策略走 CPU，视觉策略走 GPU。

NPU 后端通过 `rknn_runtime` 使用 RKNN C API：

```cmake
find_package(rknn_runtime REQUIRED)
ament_target_dependencies(my_target rknn_runtime)
```

不要从策略包目录引用私有运行库路径。当前仓库内置的 RKNN Runtime 面向 RK3588/aarch64，ONNX Runtime 面向 ARM64，并用于 Orin 原生部署。

`quadruped_flip_policy` 与无视觉 `quadruped_policy` 在 Orin 上保持 CPU/ONNX；`VisionPolicyRunner` 单独要求并显式注册 CUDA provider。ONNX Runtime 仍可把 CUDA EP 不接管的形状或辅助节点放到 CPU，但 CUDA provider 不可用时视觉策略会拒绝加载，不会把整个视觉会话静默降级成纯 CPU。Flip 在 RK3588 上加载 `.rknn` 动作模型和参考 CSV，在 Orin 上加载包含参考输出的原始 `.onnx`。IMU 由 `yesense_imu` 独立节点采集，不属于策略推理后端。

控制线程和策略线程相互独立：电机目标循环默认 `1000 Hz`，locomotion 和 FLIP 策略循环
默认 `50 Hz`，每周期预算约为 `20 ms`；推理超过该预算时，策略目标更新可能变慢并表现为抖动，
但这不能单独证明 IMU 驱动掉帧。应分别检查
`[Timing]` 中的 `max_inference_ms`、`max_policy_period_ms`、`max_imu_age_ms`，以及
`/imu/data` 的实际发布频率。

## 8. 当前边界

当前架构不再包含旧的 ROS 1 迁移脚本、独立 IMU 校准节点、旧 Stage_Wise 播放器、旧模型 golden 工具或旧 `policy/` 根目录。相关历史只用于追溯，不能作为当前命令依据。

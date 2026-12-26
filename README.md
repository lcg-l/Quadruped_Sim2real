# Quadruped Sim2real

RI-4530、RI-5036 四足机器人的 ROS 2 Humble 实机部署工程。

## 目录

```text
config/                         通用配置
robot/<robot>/{hardware,software,policy}/
scripts/                        构建、运行、停止、调零与反馈脚本
tools/model_convert/policies/    全部 ONNX 策略的统一 RKNN 转换入口
tools/debug/                     调试工具
src/                             ROS 2 软件包
docs/                            架构、部署、配置、模型和诊断文档
```

## 构建

制作或核对实机系统镜像时，参见 [实机镜像依赖清单](docs/image_dependencies.md)、
[RK3588 环境与依赖](docs/dependencies_rk3588.md) 或
[Orin 环境与依赖](docs/dependencies_orin.md)。每份平台文档已集中列出 APT、ROS、
系统 Python 和专用推理环境；不要跨平台混装。

```bash
./scripts/build.sh
```

构建脚本自动识别 RK3588 或 NVIDIA Orin：RK3588 的普通/视觉策略均启用 RKNN；Orin 的无视觉策略使用 ONNX Runtime CPU，视觉策略使用 ONNX Runtime CUDA GPU。Orin 默认从 `/opt/onnxruntime-gpu` 加载与 JetPack/CUDA 匹配的 ARM64 ONNX Runtime 1.31.1 完整 CPU+CUDA 套件；可用 `scripts/build_onnxruntime_orin.sh` 在 Orin 本机生成，也可通过 `SIM2REAL_ONNXRUNTIME_ROOT` 临时覆盖安装路径。使用 `--platform rk3588|orin` 可以显式指定目标平台。

## 部署与停止

```bash
./scripts/deploy.sh
./scripts/stop.sh
```

部署脚本使用相同平台识别：RK3588 加载 `.rknn`；Orin 的所有策略加载 `.onnx`，其中无视觉策略固定走 CPU，视觉策略固定走 CUDA GPU。

## 手柄操作

动作只能从 `TROT` 进入；`GET_UP` 由翻倒检测自动触发。

| 手柄输入 | 状态变化 |
| --- | --- |
| `LT+RT+START` | `IDLE → STAND_TRANSITION → TROT` |
| `LB` | `TROT → ROLL_LEFT → TROT` |
| `RB` | `TROT → ROLL_RIGHT → TROT` |
| `LT+RT+Y` | `TROT → 前空翻 → TROT` |
| `LT+RT+X` | `TROT → 左空翻 → TROT` |
| `LT+RT+B` | `TROT → 右空翻 → TROT` |
| `LT+RT+A` | `TROT → 后空翻 → TROT` |
| `LT+RT+LB` | `TROT ↔ HANDSTAND`，再次按下返回 `TROT` |
| `LT+RT+RB` | `TROT ↔ INVERTED`，再次按下返回 `TROT` |
| `BACK` | 任意非故障带电状态 `→ SIT_TRANSITION → IDLE` |
| `Center/HOME` | 任意状态 `→ FAULT_STOP`，立即急停 |

当前 XInput 配置将 `Center/HOME` 映射为右摇杆按下。有限动作执行期间忽略其他动作键；
`HANDSTAND` 和 `INVERTED` 只接受各自组合键返回 `TROT`。所有模式键均需释放后才能再次触发。

机器人在 `TROT` 中确认翻倒后自动执行 `TROT → GET_UP → TROT`。完整状态与安全规则见
[FSM 状态机逻辑](docs/fsm.md)。

## 调零与反馈

```bash
./scripts/moter_set_zero.sh
./scripts/moter_feedback.sh
```

## 自启服务

```bash
./scripts/service_manager.sh install
```

## 文档

从 [文档入口](docs/README.md) 开始。主控板部署、配置参考、模型转换、运行时诊断和 systemd 服务管理均已按当前目录结构整理。

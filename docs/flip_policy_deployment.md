# Flip Tracking 后空翻部署说明

本文说明当前仓库中新的 RI-4438 后空翻 Tracking 策略。它替代的是旧的
Stage_Wise 预录轨迹空翻运行链路；旧链路仍保留在
[Stage_Wise 历史说明](stage_wise_flips.md) 中，不能与本文的模型、输入或状态流程混用。

## 1. 当前实现

新方案复用 FSM 的 `FLIP_ACTIVE` 状态，但将它解释为“特技空翻准备态”。主行走策略和特技策略分开：

```text
STAND -- LT+RT+LB --> RUN -- LT+RT+LB --> FLIP（准备）
                                      \
                                       LT+RT+A --> 后空翻 Tracking
                                                      |
                                                      +--> 动作结束，回到 FLIP（准备）
FLIP -- LT+RT+LB --> RUN
```

动作执行期间只允许停止/故障事件中断。B、X、Y 仍会被识别为方向事件，但当前在 `FLIP` 中不执行动作，
仅保留后续实现的代码桩。后空翻完成后不会自动回到 RUN，操作者需要再次使用 LT+RT+LB 返回行走策略。

进入 FLIP 或触发后空翻前，部署节点要求 Flip 模型和参考数据已加载、执行器/RL gate 已通过、IMU 姿态直立且角速度稳定。
任何条件不满足时请求会被拒绝；模型缺失时系统保持 fail closed。

## 2. 文件和职责

| 文件 | 用途 |
| --- | --- |
| `policy/flip/backflip.onnx` | RL 同事提供的原始后空翻模型 |
| `policy/flip/flip_action.onnx` | 从原始模型提取的 action-only 图，输入 `[1,69]`，输出 `[1,12]` |
| `policy/flip/flip.rknn` | RKNN Toolkit2 转换后的板端推理模型 |
| `policy/flip/ri4438_backflip.npz` | 原始 131 帧参考数据 |
| `policy/flip/backflip_reference.csv` | 运行器加载的参考帧文件 |
| `policy/flip/config.yaml` | 输入输出、时序、动作缩放和 PD 参数记录 |
| `policy/flip/metadata.yaml` | 来源、合同、哈希和转换/parity 记录 |
| `tools/flip_policy/` | NPZ 转 CSV、ONNX 合同检查、action-only 提取和 RKNN 转换 |
| `src/quadruped_flip_policy/` | 独立 Flip RKNN 运行器和参考帧读取逻辑 |

Flip 不在 `policy/registry.yaml` 中作为 `policy_name` 注册。`policy_name` 仍选择 HIM/RUN 行走策略；
launch 通过 `flip_policy_model_path` 和 `flip_reference_path` 单独加载 Flip 工件。

## 3. 模型和参考数据合同

原始模型包含 `obs`、`time_step` 两个输入以及多个参考输出。部署时只将动作子图送入 RKNN：

```text
obs     float32 [1,69]  ->  actions  float32 [1,12]
```

`time_step` 和原模型中的参考输出不进入 RKNN；参考数据在启动时由 CSV 加载。运行器每 20 ms 推进一帧，
共 131 帧，`dt=0.02`，参考四元数顺序为 `wxyz`。

69 维观测固定为：

| 索引 | 内容 |
| --- | --- |
| `0:12` | 当前参考帧关节位置 `q_ref` |
| `12:24` | 当前参考帧关节速度 `dq_ref` |
| `24:30` | `R_actual.T @ R_ref` 的前两列，按行展开的 6D 相对姿态 |
| `30:33` | 实际机体系角速度 |
| `33:45` | 实际关节位置减默认关节位置 |
| `45:57` | 实际关节速度 |
| `57:69` | 上一次网络原始动作 |

关节顺序为 `FL、FR、RL、RR`，每条腿依次为 `hip、thigh、calf`。网络动作转为目标关节角：

```text
q_target = default_joint_position + action_scale * action
default_joint_position = [0.0, 0.9, -1.8] × 4
action_scale = [0.25, 0.5, 0.5] × 4
```

运行时使用 `Kp=32.5065`、`Kd=2.0694`、目标速度为 0、前馈力矩为 0，Flip 跟踪路径的力矩上限为 10 Nm。
后端还会执行关节限位、目标有效性和发送失败检查；这些参数仍属于仿真/导出合同，不能视为实机标定结论。

## 4. 转换和验证

NPZ 转换为 CSV：

```bash
python3 tools/flip_policy/npz_to_csv.py \
  --input temp/ri4438_backflip.npz \
  --output policy/flip/backflip_reference.csv \
  --force
```

只做主机侧合同、参考数据和 ONNX parity 检查：

```bash
bash tools/flip_policy/convert_flip_model.sh --validate-only
```

在安装了匹配版本 RKNN Toolkit2 的转换环境中生成/更新 RKNN：

```bash
bash tools/flip_policy/convert_flip_model.sh \
  --target rk3588 \
  --force
```

该工具必须使用 `tools/flip_policy/`，不要用 `tools/model_convert/convert_model.sh` 转换 Flip 模型；后者的合同固定为 HIM/RUN
的 `[1,282]` 输入。转换完成后应检查 `policy/flip/metadata.yaml` 中的源文件、action-only 图、RKNN 哈希和 parity。

当前 metadata 记录 `board_runtime_verified: false`。因此即使主机转换成功，也必须在目标板用板端 `librknnrt` 完成加载、
版本查询、已知输入推理和实际延迟验证后，才能进行带动力测试。

## 5. 构建和启动

Flip 运行器是独立的 `quadruped_flip_policy` 包，由 `quadruped_deploy` 链接。ARM64 且存在
`rknn/rknn_api.h` 与 `rknn/librknnrt.so` 时启用 RKNN；x86_64 开发/测试构建可关闭两套 RKNN 后端：

```bash
./build.sh --test \
  --cmake-arg -DQUADRUPED_POLICY_USE_RKNN=OFF \
  --cmake-arg -DQUADRUPED_FLIP_POLICY_USE_RKNN=OFF
source install/setup.bash
```

部署 launch 默认加载：

```text
<policy_root>/flip/flip.rknn
<policy_root>/flip/backflip_reference.csv
```

如果任一文件不存在、参考帧合同不匹配或 RKNN runner 初始化失败，节点可以保持非 Flip 状态运行，
但不会接受进入 FLIP 或触发后空翻的请求。

## 6. 当前边界和验收顺序

当前已完成的是主机侧模型合同、参考数据转换、独立运行器、FSM 接线和编译/单元测试；尚未由此证明实机后空翻成功。
建议按以下顺序验收：

1. 在目标板确认 RKNN runtime、驱动版本、`flip.rknn` 哈希和 runner 初始化。
2. 无动力确认 IMU 四元数、角速度、12 个关节顺序/方向/零位及参考 CSV 首帧。
3. 在机械支撑和物理急停可用条件下，确认 `STAND -> RUN -> FLIP` 状态切换，但不触发 A。
4. 逐步验证一次完整 131 帧动作，检查 50 Hz 推理周期、目标限位、力矩限制、落地姿态和故障停止。
5. 动作稳定后再次按 LB 返回 RUN，确认普通 HIM 策略历史与 Flip 上下文隔离。

旧 Stage_Wise 轨迹的接触/转角验收、CSV 目录和力矩包络不适用于本 Tracking 模型；不要将旧轨迹文件或旧增益直接混入新链路。

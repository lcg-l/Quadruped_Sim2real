# 策略与模型部署

## 1. 工件目录

每个机器人拥有独立策略目录：

```text
robot/<robot>/policy/locomotion/
  config.yaml
  policy.onnx
  policy_compatible.onnx
  policy.rknn

robot/<robot>/policy/flips/
  config.yaml
  backflip.onnx
  frontflip.onnx
  leftflip.onnx
  rightflip.onnx
  npz/
    ri4438_backflip.npz
    ri4438_frontflip.npz
    ri4438_leftflip.npz
    ri4438_rightflip.npz
```

四个方向统一由根目录的 ONNX 直接读取，参考轨迹嵌入 ONNX；`npz/` 下的文件是训练与重新导出
时使用的源文件，不是运行时输入。运行器只读取根目录四个 ONNX。

运行时模型路径由 launch 根据 `robot_root` 注入，不再从旧的仓库根 `policy/` 目录读取。

## 2. Locomotion/SuperMimic 模型

RI-4530 的视觉 locomotion 工件位于：

```text
robot/ri_4530/policy/locomotion/vision/
  policy.onnx
  policy.json
```

`policy.json` 是视觉 runner 的运行时合同。启动时会校验训练机器人、关节顺序、默认姿态、动作缩放，
以及五个输入和六个输出的名称与形状。视觉模型只替换正常 TROT 的 locomotion 策略；起身、翻滚、
倒立等状态仍使用各自已有策略。相机不存在时，launch 不加载该模型，原盲走模型路径和后端保持不变。

入口脚本：

```bash
tools/model_convert/locomotion/convert_model.sh
```

该流程检查 ONNX、profile、输入输出名称、数据类型和固定形状，并生成面向 RK3588 的 RKNN。默认输入输出合同为：

```text
obs_history: float32 [1,235]
actions:     float32 [1,12]
```

235 维由 5 帧、每帧 47 维组成，历史顺序为 `frame_major_oldest_first`。动作按共享默认姿态和动作缩放转换为 12 个目标关节角。

常用检查：

```bash
tools/model_convert/locomotion/convert_model.sh --validate-only
tools/model_convert/locomotion/convert_model.sh --dry-run
```

替换已存在的 RKNN 前必须明确使用 `--force`，并保留对应 ONNX、兼容 ONNX、profile 和转换记录。

## 3. Flip Tracking 转换

每个机器人 `policy/flips/config.yaml` 的 `onnx_directions` 固定列出后、前、左、右四个方向，
`directions` 同时记录各方向模型、源 NPZ 和期望帧数。运行器从根目录 ONNX 的
`joint_pos`、`joint_vel`、`body_quat_w` 输出提取配置帧数的参考。运行时不读取或校验 ONNX
嵌入元数据、哈希、来源、关节名、默认姿态或训练合同；替换模型后只要实际张量接口可执行即可加载。
运行输入是 69 维观测和从零起始的参考帧号，推理返回 12 维动作。

当前 RI-4530 四个方向均使用根目录下的 ONNX。`*_action.onnx`、`*_metadata.yaml`、RKNN
和 CSV 都是历史转换产物，不属于当前运行时文件集。

部署使用训练导出的完整 Tracking ONNX，不提取 action-only 图。每个模型必须包含：

```text
obs       float32 [1,69]
time_step float32 [1,1]
actions   float32 [1,12]
joint_pos、joint_vel、body_quat_w 参考输出
```

NPZ 只作为训练和模型导出的源文件。四个 ONNX 必须包含 `obs[1,69]`、`time_step[1,1]` 输入，
并输出动作和参考轨迹。运行器只检查这些必需张量的名称、float32 类型和形状，并在启动时按
配置的 `frame_count` 提取参考；单个方向不可用不会阻塞其他方向。

## 4. 运行时动作和安全限制

### 4.1 Locomotion 与 FLIP 的后端边界

部署入口的 `cpu|npu` 参数只控制 locomotion/SuperMimic 模型：

- `cpu` 加载 `policy.onnx`，通过 `onnx_runtime` 在 CPU 上推理。
- `npu` 加载 `policy.rknn`，通过 `rknn_runtime` 在 NPU 上推理。
- FLIP Tracking 由独立的 `quadruped_flip_policy` runner 执行，按机器人配置逐方向选择后端，与步态的 `cpu|npu` 参数无关。
- IMU 由独立的 `yesense_imu` 节点提供，不属于策略推理后端。

locomotion 和 FLIP 都以配置中的 `50 Hz` 运行。CPU 模式下 locomotion 的单次推理应稳定
低于 `20 ms` 周期，否则可能出现策略周期拉长、目标更新不均匀和行走抖动。FLIP 动作
异常不能直接归因于 CPU locomotion 推理，应单独检查对应 FLIP 模型加载、参考轨迹、IMU
姿态连续性和电机反馈。

两种策略均使用 12 关节顺序：`FL、FR、RL、RR`，每条腿为 `hip、thigh、calf`。SuperMimic 与 Flip 的动作都必须经过关节限位、目标有效性和后端发送检查。

Flip 的状态入口、完成后的返回路径以及安全 gate 见 [FSM 状态机逻辑](fsm.md)；模型缺失、参考文件缺失或 runner 初始化失败时，部署层不会接受对应方向的动作请求。

## 5. RKNN Runtime

当前统一运行时位于 `src/rknn_runtime/`，版本记录在 `rknn/runtime_version.json`。下游 CMake 包使用：

```cmake
find_package(rknn_runtime REQUIRED)
ament_target_dependencies(my_target rknn_runtime)
```

不要重新复制 `librknnrt.so` 或直接引用策略包内的私有路径。板端验证至少应包含 runtime/driver 查询、`rknn_init`、输入输出属性检查和已知向量推理。

## 6. 工件验收

- profile 与实际模型名称、形状和输入输出名称一致。
- ONNX checker 和模型合同检查通过。
- RKNN 转换目标为实际板型，通常为 `rk3588` 或 `rk3588s`。
- RKNN 在目标板成功加载，且驱动版本匹配。
- 无动力推理误差在已批准的范围内。
- 工件和配置来自同一导出/转换批次。
- 替换模型后重新构建或重启部署节点。

无动力推理通过不代表运动控制已经验收。

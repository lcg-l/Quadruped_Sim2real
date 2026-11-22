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
  ri4438_backflip.npz
  backflip_reference.csv
  backflip.rknn
  frontflip.onnx
  ri4438_frontflip.npz
  frontflip_reference.csv
  frontflip.rknn
  leftflip.onnx
  ri4438_leftflip.npz
  leftflip_reference.csv
  leftflip.rknn
  rightflip.onnx
  ri4438_rightflip.npz
  rightflip_reference.csv
  rightflip.rknn
  manifest.json
```

运行时模型路径由 launch 根据 `robot_root` 注入，不再从旧的仓库根 `policy/` 目录读取。

## 2. Locomotion/SuperMimic 模型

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

每个机器人 `policy/flips/config.yaml` 的 `onnx_directions` 显式指定使用原始 ONNX 的方向。RI-4530 的前翻与右侧翻加载 `tracking_onnx/frontflip.onnx`、`tracking_onnx/rightflip.onnx`，不使用外部 CSV 或旧 RKNN。加载时从同一 ONNX 的 `joint_pos`、`joint_vel`、`body_quat_w` 提取完整参考，包括训练中的过渡和站立尾段。运行输入是 69 维观测和 0 起始的参考帧号，推理只取 12 维动作；末帧不循环。正常部署默认允许请求这两个方向，并保留原有起翻条件；可用 `onnx_flips_enabled:=false` 关闭。未通过实机验收。

列表之外的方向继续使用现有 RKNN 与对应 CSV。以下转换仅用于这些 RKNN 方向。

入口脚本：

```bash
tools/model_convert/flips/convert_flip_model.sh
```

Flip 原始模型可能包含 `obs`、`time_step` 和参考输出；部署时提取 action-only 图：

```text
obs float32 [1,69] -> actions float32 [1,12]
```

参考数据由 NPZ 转成运行时 CSV：

```bash
python3 tools/model_convert/flips/npz_to_csv.py \
  --input robot/ri_4530/policy/flips/ri4438_backflip.npz \
  --output robot/ri_4530/policy/flips/backflip_reference.csv
```

参考轨迹帧数由 NPZ/CSV 数据决定，不作为固定合同值。合同仍校验轨迹非空、各数组帧数一致、帧号连续、`0.02 s` 间隔、`50 Hz` 和四元数顺序 `wxyz`。转换脚本会逐方向处理，缺少或转换失败的方向只输出警告并跳过。运行器在启动时逐方向加载，单个方向不可用不会阻塞其他方向；旧的 `flip.rknn` + `backflip_reference.csv` 可作为后空翻回退。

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

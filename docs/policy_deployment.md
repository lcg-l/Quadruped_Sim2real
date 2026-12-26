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
  backflip.rknn
  backflip_reference.csv
  frontflip.onnx
  frontflip.rknn
  frontflip_reference.csv
  leftflip.onnx
  leftflip.rknn
  leftflip_reference.csv
  rightflip.onnx
  rightflip.rknn
  rightflip_reference.csv
  npz/
    ri4438_backflip.npz
    ri4438_frontflip.npz
    ri4438_leftflip.npz
    ri4438_rightflip.npz
```

四个方向的 ONNX 同时是 Orin 运行模型和 RKNN 转换源；RK3588 读取四个 RKNN 动作模型及对应参考 CSV。
`*_action.onnx` 是临时转换产物，转换脚本在临时目录中生成并自动清理。

运行时模型路径由 launch 根据 `robot_root` 注入，不再从旧的仓库根 `policy/` 目录读取。

## 2. Locomotion/SuperMimic 模型

RI-4530 的视觉 locomotion 工件位于：

```text
robot/ri_4530/policy/locomotion/vision/
  policy.onnx
  policy.rknn
  policy.json
```

`policy.json` 是视觉 runner 的运行时合同；RK3588 加载 `policy.rknn` 并使用 NPU，Orin 加载 `policy.onnx` 并要求 CUDA GPU provider。启动时会校验训练机器人、关节顺序、默认姿态、动作缩放，
以及五个输入和六个输出的名称与形状。视觉模型只替换正常 TROT 的 locomotion 策略；起身、翻滚、
倒立等状态仍使用各自的平台对应模型。相机不存在时，launch 不加载视觉模型，继续使用盲走模型。

入口脚本（仅允许在实际 RK3588 板运行）：

```bash
tools/model_convert/convert_all_policies.sh
```

该流程检查 ONNX 模型、解析固定批量输入形状，并在 RK3588 板上生成 RKNN。转换脚本会检查
物理平台、Python 3.10、ONNX 1.16.1 和 RKNN Toolkit2 2.3.2；在 Orin 或通用主机上直接拒绝执行。
运行时 SuperMimic 输入输出合同为：

```text
普通策略 obs_history: float32 [1,235]
姿态策略 obs_history: float32 [1,240]
actions:     float32 [1,12]
```

普通策略的 235 维由 5 帧、每帧 47 维组成。HANDSTAND 与 INVERTED 每帧额外包含一维
`return_progress`，得到 240 维。历史顺序均为 `frame_major_oldest_first`。动作按共享默认姿态和
动作缩放转换为 12 个目标关节角。

HANDSTAND 使用 RI-4438 Handstand SuperMimic 训练的第 20000 轮模型，工件目录为 `robot/ri_4530/policy/locomotion/handstand/`。
它与 TROT 共用观测构造、历史初始化和动作限幅链路，以 50 Hz 推理。步态周期为 0.5 s，
当 `hypot(vx, vy) + abs(wz) <= 0.1` 时两个相位特征均为零。速度指令范围依次为
`[-0.4, 0.4]` m/s、`[-0.25, 0.25]` m/s、`[-0.6, 0.6]` rad/s。

HANDSTAND 与 INVERTED 的退出不是立即切换模型。第二次按下各自组合键后，部署层将速度指令和
相位置零，并在 50 Hz 成功推理步上把 `return_progress` 从 0 推进到 1：1.5 秒返回、0.5 秒保持，
完成后才切回 TROT。传感器同步失败或推理失败时进度不会前进。

先按 [RK3588 环境与依赖](dependencies_rk3588.md) 在板端系统 Python 中安装转换依赖：

```bash
tools/model_convert/convert_all_policies.sh \
  --model handstand --model inverted
```

不使用虚拟环境，也不要在 Orin 安装 RKNN Toolkit2。RKNN 模型必须在实际部署的
RK3588 板端转换，以板端转换结果为精度验收对象。Orin 直接使用 ONNX，不执行该转换入口。

`--model` 可以重复指定，只转换选中的模型；省略时才处理全部模型。转换工具根据 ONNX、RKNN
的 SHA256、目标平台和姿态模型的物理 RK3588 转换标记跳过匹配工件。使用 `--force` 可强制重建
选中的工件，转换记录保存在策略根目录的 `.rknn_conversion_manifest.json`。

## 3. Flip Tracking 转换

每个机器人 `policy/flips/config.yaml` 的 `directions` 记录四个方向的 RKNN、ONNX、参考 CSV、源 NPZ
和各后端期望帧数。运行输入是 69 维观测，推理返回 12 维动作；RKNN 的参考数据由 CSV 提供，ONNX 的参考数据由模型输出提供。

转换从完整 Tracking ONNX 临时提取 action-only 图，再导出 RKNN；临时 ONNX 在成功、失败或中断后
都会清理，不属于策略目录。源模型必须包含：

```text
obs       float32 [1,69]
time_step float32 [1,1]
actions   float32 [1,12]
joint_pos、joint_vel、body_quat_w 参考输出
```

NPZ 只作为参考 CSV 的转换源。运行器检查 `[1,69] -> [1,12]` 动作合同；RKNN 按 `frame_count` 校验 CSV，ONNX 按 `onnx_frame_count` 读取参考输出。单个方向不可用不会阻塞其他方向。

## 4. 运行时动作和安全限制

### 4.1 Locomotion 与 FLIP 的后端边界

部署入口按平台和策略类型选择后端：

- RK3588：locomotion、姿态和 Flip 加载 `.rknn`，Flip 另读参考 CSV。
- Orin：无视觉 locomotion、姿态和 Flip 加载 `.onnx` 并使用 CPU；视觉 locomotion 加载 `.onnx` 并使用 CUDA GPU。Flip 从 ONNX 读取参考输出。
- IMU 由独立的 `yesense_imu` 节点提供，不属于策略推理后端。

locomotion 和 Flip 都以配置中的 `50 Hz` 运行。单次推理应稳定低于 `20 ms` 周期，否则可能出现
策略周期拉长、目标更新不均匀和行走抖动。Flip 动作异常应单独检查对应模型加载、参考轨迹、IMU
姿态连续性和电机反馈。

两种策略均使用 12 关节顺序：`FL、FR、RL、RR`，每条腿为 `hip、thigh、calf`。普通 SuperMimic
动作保留关节位置限位；四方向 Flip Tracking 为完整执行策略目标，不进行关节位置截断。两者仍会执行
目标有限值、反馈状态、目标跟踪误差、力矩限幅和后端发送检查。

GET_UP 使用原始策略动作计算关节目标，不施加动作或关节位置截断；有限值、反馈状态、目标跟踪误差、
力矩限幅和停止保护保持启用。TROT、HANDSTAND、INVERTED 和 ROLL 继续使用原有动作与关节位置限位。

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

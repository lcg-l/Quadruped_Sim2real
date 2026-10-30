# quadruped_deploy（ROS 2 Humble）

`quadruped_deploy_node` 是 RI-4530/RI-5036 真机的唯一高层部署节点，保持 ROS 2
Humble/ament 接口，运行 1 kHz 电机目标循环、50 Hz HIM 策略循环、50 Hz Flip Tracking 循环和 50 Hz 安全监视循环。

## 操作流程

节点启动后状态为 `IDLE`，不会连续发送零增益控制帧。参考项目的手柄流程为：

```text
物理上电
  -> LT + RT + Start：STAND_TRANSITION，3 s 平滑插值到站姿
  -> 插值完成后：STAND
  -> LT + RT + LB：RUN（只能从 STAND 进入）
  -> LT + RT + LB：FLIP（特技准备态）
  -> LT + RT + A：一次后空翻 Tracking，完成后保持 FLIP
  -> LT + RT + LB：RUN
  -> LT + RT + RB：SIT_TRANSITION，3 s 平滑插值到趴姿
  -> 插值完成后：SIT
  -> Back 或 Center：stop_and_flush，IDLE
```

Start 和 RB 是保持型命令，LB 在释放或任一扳机释放后重新锁存；Center 是保持型停止命令。
两只扳机必须同时按下才接受模式命令。左摇杆分别提供 `vel_x/vel_y`，右摇杆横向提供
`ang_vel_z`。所有执行器和 RL gate 通过后，LB 才能进入策略运行态。

## 策略契约

策略包提供单帧 47 维、六帧 `frame_major_current_first` 历史（282 维）和 12 维动作输出。部署节点
不做旧 observation scale 或二次归一化，动作使用
`default_joint + action * [0.25, 0.5, 0.5] x 4`。模型和 metadata 路径由
`deploy_ri_4530.launch.py` 注入；源码入口可用 `./scripts/deploy.sh cpu` 或
`./scripts/deploy.sh npu` 选择 `policy.onnx` 或 `policy.rknn`。模型不存在、
形状错误或 metadata 不匹配时节点仍可启动到非 RL 状态，但 LB 不会进入 RL。

Flip 是独立策略，不使用上述 282 维合同。其运行模型为
Flip tracking 策略按方向放在
`robot/<robot_name>/policy/flips/`：模型使用
`backflip.rknn`、`frontflip.rknn`、`leftflip.rknn`、`rightflip.rknn`，参考文件使用
`backflip_reference.csv`、`frontflip_reference.csv`、`leftflip_reference.csv`、
`rightflip_reference.csv`。输入为 `float32 [1,69]`，输出为 `float32 [1,12]`，
参考数据帧数由各方向文件决定，运行频率为 50 Hz。启动时每个方向独立加载；某个方向缺失或 runner 初始化失败只会使该方向不可用，其他方向仍可使用。
旧的 `flip.rknn` + `backflip_reference.csv` 工件仍可作为后空翻回退。
FLIP 模式中的方向请求为：`Y` 前空翻、`X` 左空翻、`B` 右空翻、`A` 后空翻。
Flip 的时序、张量形状、动作缩放、Kp/Kd 和力矩上限由同目录的 `config.yaml`、参考数据和
模型合同工具共同约束并在启动时校验；部署节点不再维护第二份 Flip 数值参数。启用观测日志时，
每次 Flip 还会在 `obs_logging/save_path` 写入 `flip-*.csv`，包含实际 69 维输入、12 维原始动作、
参考帧、真实反馈和目标角，用于逐帧复现部署行为。

## ROS 接口

- 订阅：`/imu/data`、`/joy_msg`、`/cmd_vel`
- 发布：`qd_motor_state`、`qd_motor_target`
- 共享设备参数：`config/devices.yaml`
- 机器人电机参数：`robot/<robot_name>/hardware/config.yaml`
- 手柄与命令参数：`config/joy.yaml`
- 共享关节顺序与安全参数：`config/hardware.yaml`
- 型号专用电机与 PD 参数：`robot/<robot_name>/hardware/config.yaml`
- 型号专用姿态、关节限位与循环频率：`robot/<robot_name>/software/config.yaml`
- HIM profile 与模型：`robot/<robot_name>/policy/locomotion/`
- Flip 模型与参考：`robot/<robot_name>/policy/flips/`

`/cmd_vel` 是 ROS 命令发布器的兼容回退；默认优先使用 `/joy_msg` 的直接摇杆值。
命令超过 `command/timeout_sec` 后自动归零。

## 观测日志

节点在每次运行中默认把策略每一步实际使用的数据落盘，用于事后与仿真对比和复现限幅、
推理异常。日志不依赖话题或 `rosbag`，默认写到
`$HOME/sim2real_logs/obs/<策略名>-<时间戳>.obslog`，每条记录包含 282 维
`policy_input`（与送进网络的张量逐元素一致）、网络原始动作、限幅后动作、下发关节目标，
以及 `policy_time`、`inference_ms`、`generation` 和 `fsm_state`；文件头写入策略名与
实际模型路径，使日志可以自证与哪份工件同源。

`ObsRecorder` 的热路径只做定长拷贝进环形缓冲，写入由独立线程批量完成且不在控制回路
`fsync`；队列满时丢弃并计数，不阻塞 50 Hz 策略循环。实际代价可从 `[Timing]` 的
`obslog_*` 字段确认。读取方式、容量上限和关闭方法见
[运行时诊断指南](../../docs/runtime_diagnostics.md)。

## 构建与验证

目标环境为 Ubuntu 22.04 / ROS 2 Humble，使用原生 ament/colcon 构建：

```bash
./scripts/build.sh --test
source install/setup.bash
ros2 launch quadruped_deploy deploy_ri_4530.launch.py --show-args
```

构建测试与硬件验证边界见 [构建与验证](../../docs/build_and_validation.md)；完整部署流程见 [主控板部署](../../docs/deployment.md)。
ARM/RKNN 实际推理、串口/CAN 与电机起停仍须在目标板验收。

源码态使用仓库根 `scripts/deploy.sh`，脚本会把 `config/` 和选定的 `robot/<robot_name>/` 传给 launch。
安装态的 launch 默认从 `share/quadruped_deploy/config/` 和 `share/quadruped_deploy/robot/` 加载目录树。

当前串口通过 devices.yaml 的显式稳定路径与 serial_id 绑定；SDK 仍支持 Serial_Type 前缀发现。
手柄 dev 可以使用实机稳定路径。执行器和 RL gate 默认全部为 `false`。此外，当前 ONNX SHA256 为
`312b9d0c7c82dc76af2497e59c5d12ce29b55238be3260024b6d98190f8abe2d`，与 metadata
声明的源 ONNX 哈希、兼容 ONNX、RKNN 和 metadata 已在转换批次内绑定。源 ONNX 中的 opset-18 `ReduceL2`
已在转换图中等价改写为 `Mul -> ReduceSum -> Sqrt`（`policy_compatible.onnx`）。
当前板端 Runtime 为 2.3.2、驱动为 0.9.8；生产 `RknnPolicyRunner` 与独立 C API
已通过 1206 帧无动力回放，与 ONNX 对比最大绝对偏差 0.00677。运行库版本见
`src/rknn_runtime/rknn/runtime_version.json`；无动力推理验证不代替实机运动验收。

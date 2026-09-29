# quadruped_deploy（ROS1 Noetic）

`quadruped_deploy_node` 是 RI-4438 真机的唯一高层部署节点，保持 ROS1
Noetic/catkin 接口，运行 1 kHz 电机目标循环、50 Hz HIM 策略循环和 50 Hz 安全监视循环。

## 操作流程

节点启动后状态为 `IDLE`，不会连续发送零增益控制帧。参考项目的手柄流程为：

```text
物理上电
  -> LT + RT + Start：STAND_TRANSITION，3 s 平滑插值到站姿
  -> 插值完成后：STAND
  -> LT + RT + LB：RUN（只能从 STAND 进入）
  -> LT + RT + LB：STAND_TRANSITION，再回到 STAND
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
`deploy_htdw_4438.launch` 注入。模型不存在、
形状错误或 metadata 不匹配时节点仍可启动到非 RL 状态，但 LB 不会进入 RL。

## ROS 接口

- 订阅：`/imu/data`、`/joy_msg`、`/cmd_vel`
- 发布：`qd_motor_state`、`qd_motor_target`
- 共享设备参数：`policy_root/devices.yaml`
- 机器人参数：`policy_root/htdw_4438_hardware.yaml`
- 手柄与命令参数：`policy_root/joy.yaml`
- 安全参数：`policy_root/safety.yaml`
- HIM profile 与模型：`policy_root/policy_name/`

`/cmd_vel` 是 ROS 命令发布器的兼容回退；默认优先使用 `/joy_msg` 的直接摇杆值。
命令超过 `command/timeout_sec` 后自动归零。

## 观测日志

节点在每次运行中默认把策略每一步实际使用的数据落盘，用于事后与仿真对比和复现限幅、
推理异常。日志不依赖话题或 `rosbag`，默认写到
`$HOME/sim2real_logs/obs/<策略名>-<时间戳>.obslog`，每条记录包含 282 维
`policy_input`（与送进网络的张量逐元素一致）、网络原始动作、限幅后动作、下发关节目标，
以及 `policy_time`、`inference_ms`、`generation` 和 `fsm_state`；文件头写入策略名与
`policy.rknn` 的 SHA256，使日志可以自证与哪份工件同源。

`ObsRecorder` 的热路径只做定长拷贝进环形缓冲，写入由独立线程批量完成且不在控制回路
`fsync`；队列满时丢弃并计数，不阻塞 50 Hz 策略循环。实际代价可从 `[Timing]` 的
`obslog_*` 字段确认。读取方式、容量上限和关闭方法见
[运行时诊断指南第 8 节](../../docs/runtime_diagnostics.md)。

## 构建与验证

目标环境是 Ubuntu 20.04 + ROS1 Noetic。Ubuntu 22.04 开发机应使用仓库的 Noetic
容器脚本进行 catkin 构建，ARM/RKNN 链接和真实模型推理必须在目标板验证：

```bash
./scripts/build_noetic.sh --dry-run
./scripts/build_noetic.sh
```

主机侧已覆盖 policy/FSM/deploy 纯 C++ 测试和 ROS1 头文件桩语法检查；真实 Noetic
catkin、RKNN、串口/CAN 和电机起停仍需在 Ubuntu 20.04 实机执行，并记录在工作区测试报告中。

源码态使用仓库根 `scripts/deploy.sh`，脚本会把仓库根 `policy/` 作为
`policy_root` 传给 launch。安装态的 launch 默认从
`share/quadruped_deploy/policy/` 加载同一目录树。

当前串口拓扑使用参考项目的 `robot/Serial_Type: /dev/ttyACM` 发现方式，并按硬件配置中
每个 CAN port 的 `serial_id` 映射；没有 `Serial_Type` 时才使用显式稳定串口绑定。手柄仍需替换为
实机 `/dev/input/by-id` 路径。执行器和 RL gate 默认全部为 `false`。此外，当前 ONNX SHA256 为
`312b9d0c7c82dc76af2497e59c5d12ce29b55238be3260024b6d98190f8abe2d`，与 metadata
声明的源 ONNX 哈希、兼容 ONNX、RKNN 和 metadata 已在转换批次内绑定。源 ONNX 中的 opset-18 `ReduceL2`
不受板端 RKNN Runtime 1.6.0 支持，转换批次已把它改写为 `Mul -> ReduceSum -> Sqrt`
（`policy_compatible.onnx`）。板端 Runtime 的加载和已知向量推理已由
`tools/model_convert/board_runtime_check.py` 在 RK3588 上用捆绑的 `librknnrt.so` 1.6.0 验证通过
（4/4 golden 向量，最大绝对偏差 0.0088，容差 0.02）；`quadruped_deploy` 节点自身的实机起停验收仍需执行。

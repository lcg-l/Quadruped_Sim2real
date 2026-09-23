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
`ae99fd34201646e3034901be9a682509c02f98160cd98451b7aa69024bfec795`，与 metadata
声明的源 ONNX 哈希、兼容 ONNX、RKNN 和 metadata 已在转换批次内绑定；目标板 Runtime 的加载和已知向量推理仍需实机验证，
因此当前节点不能把 HIM bundle 视为已完成板端验收。

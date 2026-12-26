# Quadruped Sim2real 文档

本文档对应当前 ROS 2 Humble 工作区。当前主链路使用 `quadruped_deploy_node`、机器人型号配置树、TROT 与左右打滚 SuperMimic 策略和独立的 Flip Tracking 策略。

## 推荐阅读顺序

1. [FSM 状态机逻辑](fsm.md)
2. [系统架构](architecture.md)
3. [构建与验证](build_and_validation.md)
   - [实机镜像依赖清单](image_dependencies.md)
   - [RK3588 环境与依赖](dependencies_rk3588.md)
   - [Orin 环境与依赖](dependencies_orin.md)
4. [配置参考](configuration.md)
5. [主控板部署](deployment.md)
6. [策略与模型部署](policy_deployment.md)
7. [运行时诊断](runtime_diagnostics.md)
8. [systemd 服务管理](service_manager.md)

旧的 Stage_Wise 预录轨迹资料位于 [归档说明](archive/stage_wise_flips.md)，不适用于当前默认部署链路。

## 当前入口

```text
scripts/build.sh                 构建和测试
scripts/deploy.sh                启动 ri_4530 部署
scripts/stop.sh                  优雅停止部署
scripts/moter_feedback.sh       读取电机反馈
scripts/moter_set_zero.sh        电机调零
scripts/service_manager.sh       systemd 服务管理
```

默认机器人为 `ri_4530`。可通过 `SIM2REAL_ROBOT_NAME`、`SIM2REAL_CONFIG_ROOT`、`SIM2REAL_ROBOT_ROOT` 和 `SIM2REAL_POLICY_NAME` 选择运行时配置。型号由 `quadruped_config` 根据 `robot/` 下包含 `hardware/config.yaml` 的目录自动发现。

## 安全边界

文档中的构建通过、模型检查和无动力回放不代表机器人可以安全运动。带动力运行前必须完成物理急停、设备身份、串口/CAN、反馈、限力、watchdog、PD 参数和板端 RKNN 的独立验收。软件停止流程不能替代物理急停和人工监护。

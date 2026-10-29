# Stage_Wise 空翻历史归档

本文仅记录旧的 Stage_Wise 预录轨迹链路，不是当前部署指南。

## 当前状态

后续架构简化已经删除旧的 Stage_Wise 导出脚本、旧轨迹运行代码和旧策略目录。当前主链路使用独立的 Flip Tracking RKNN 模型、参考 CSV 和 `quadruped_flip_policy` runner；请阅读 [策略与模型部署](../policy_deployment.md)。

## 历史内容边界

旧方案曾使用预录关节目标和阶段性增益播放左右翻、前翻和后翻轨迹，并通过姿态恢复条件结束动作。其 CSV、回放 JSON、旧力矩包络和旧按键流程不能直接用于当前代码。

归档资料中的训练工程路径、模型来源、仿真结果和旧机器人型号只具有历史追溯价值。它们不代表当前仓库仍包含对应工具，也不代表完成了实机验收。

## 迁移结论

- 当前 Flip 运行频率、输入维度和参考数据格式以 `robot/<robot>/policy/flips/config.yaml` 为准。
- 当前 Flip 通过 FSM 的 `FLIP` 准备态进入，并由 `LT + RT + A` 触发后空翻 Tracking。
- B/X/Y 方向事件目前不是当前后空翻模型的可执行动作接口。
- 当前模型缺失、参考数据缺失、runner 初始化失败或安全 gate 未通过时必须保持 fail-closed。

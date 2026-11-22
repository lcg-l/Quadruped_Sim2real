#ifndef QUADRUPED_FSM_CONTROL_STATE_MACHINE_H
#define QUADRUPED_FSM_CONTROL_STATE_MACHINE_H

#include "quadruped_fsm/fsm_types.h"

namespace quadruped_fsm
{

struct StateMachineConfig
{
    // 接受带电操作请求前始终要求电机反馈健康。启用此选项时，还要求 IMU 健康。
    bool require_healthy_imu_for_enable{false};
    bool require_fresh_joystick_for_enable{false};
    // 手柄流丢失时，完成正在执行的空翻，再受控趴下并进入 IDLE。
    bool sit_on_joystick_loss{false};
};

class ControlStateMachine
{
public:
    explicit ControlStateMachine(const StateMachineConfig& config = StateMachineConfig{}) noexcept;

    // 处理离散操作事件。输入来自同一控制时刻的采样，也用于带电切换和故障门控。
    FsmOutput handle(ControlEvent event, const FsmInput& input = FsmInput{}) noexcept;

    // 推进动作完成及健康状态相关切换。STAND 完成后进入 RUN；正常 SIT 完成后停止到 IDLE。
    FsmOutput update(const FsmInput& input = FsmInput{}) noexcept;

    ControlState state() const noexcept { return state_; }
    std::uint64_t generation() const noexcept { return generation_; }
    const StateMachineConfig& config() const noexcept { return config_; }

private:
    FsmOutput makeOutput() const noexcept;
    FsmOutput transitionTo(ControlState next) noexcept;
    FsmOutput stopToDisabled() noexcept;
    FsmOutput stopToFault() noexcept;
    FsmOutput sitForJoystickLoss() noexcept;
    FsmOutput startFlip(ControlEvent event, const FsmInput& input) noexcept;
    FsmOutput beginNormalStop(const FsmInput& input) noexcept;
    FsmOutput beginEmergencyStop(const FsmInput& input) noexcept;
    bool shouldFault(const FsmInput& input) const noexcept;
    bool shouldSitForJoystickLoss(const FsmInput& input) const noexcept;
    bool poweredTransitionPermitted(const FsmInput& input) const noexcept;

    StateMachineConfig config_{};
    ControlState state_{ControlState::PRONE_DISABLED};
    std::uint64_t generation_{1U};
    bool sit_after_flip_{false};
    bool flip_motion_running_{false};
    bool stop_after_sit_{false};
    ControlState get_up_return_state_{ControlState::RL_ACTIVE};
};

}  // 命名空间结束：quadruped_fsm

#endif  // 头文件保护结束：QUADRUPED_FSM_CONTROL_STATE_MACHINE_H。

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
    // 非空翻状态下，手柄流丢失时受控趴下并进入 IDLE。
    bool sit_on_joystick_loss{false};
};

class ControlStateMachine
{
public:
    explicit ControlStateMachine(const StateMachineConfig& config = StateMachineConfig{}) noexcept;

    /**
     * @brief	处理离散操作事件。
     * @param[in]	event 本次操作事件。
     * @param[in]	input 同一控制时刻的健康和许可快照。
     * @return	本次状态切换和动作请求。
     */
    FsmOutput handle(ControlEvent event, const FsmInput& input = FsmInput{}) noexcept;

    /**
     * @brief	推进动作及健康状态切换。普通启动进入 TROT，空翻准备和恢复完成后进入 STAND。
     * @param[in]	input 同一控制时刻的输入快照。
     * @return	本次状态切换和动作请求。
     */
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
    FsmOutput requestFlip(FlipMotion motion, const FsmInput& input) noexcept;
    FsmOutput updateFlip(const FsmInput& input) noexcept;
    bool inFlipStance() const noexcept;
    FsmOutput beginNormalStop(const FsmInput& input) noexcept;
    FsmOutput beginEmergencyStop(const FsmInput& input) noexcept;
    bool shouldFault(const FsmInput& input) const noexcept;
    bool shouldSitForJoystickLoss(const FsmInput& input) const noexcept;
    bool poweredTransitionPermitted(const FsmInput& input) const noexcept;

    StateMachineConfig config_{};
    ControlState state_{ControlState::PRONE_DISABLED};
    std::uint64_t generation_{1U};
    bool sit_after_flip_{false};
    bool stop_after_sit_{false};
    ControlState flip_return_state_{ControlState::PRONE_DISABLED};
    FlipMotion pending_flip_{FlipMotion::NONE};
    double pending_flip_deadline_{0.0};
    double flip_final_sent_at_{0.0};
    double flip_stable_since_{0.0};
    double flip_last_stable_at_{0.0};
    ControlState get_up_return_state_{ControlState::RL_ACTIVE};
    ControlState handstand_return_state_{ControlState::RL_ACTIVE};
    ControlState inverted_return_state_{ControlState::RL_ACTIVE};
};

}  // 命名空间结束：quadruped_fsm

#endif  // 头文件保护结束：QUADRUPED_FSM_CONTROL_STATE_MACHINE_H。

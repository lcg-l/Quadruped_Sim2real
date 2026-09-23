#ifndef QUADRUPED_FSM_CONTROL_STATE_MACHINE_H
#define QUADRUPED_FSM_CONTROL_STATE_MACHINE_H

#include "quadruped_fsm/fsm_types.h"

namespace quadruped_fsm
{

struct StateMachineConfig
{
    // Motor feedback is always required before accepting a powered operator
    // request. IMU health is required as well when this option is enabled.
    bool require_healthy_imu_for_enable{false};
    bool require_fresh_joystick_for_enable{false};
    bool stop_on_joystick_loss{false};
};

class ControlStateMachine
{
public:
    explicit ControlStateMachine(const StateMachineConfig& config = StateMachineConfig{}) noexcept;

    // Handle a discrete operator event. The input is sampled at the same
    // control instant and is also used for powered-transition/fault gating.
    FsmOutput handle(ControlEvent event, const FsmInput& input = FsmInput{}) noexcept;

    // Advance completion and health-dependent transitions. In particular,
    // STANDING_UP -> STAND_HOLD and LYING_DOWN -> PRONE_ENABLED happen only
    // when interpolation_finished is true.
    FsmOutput update(const FsmInput& input = FsmInput{}) noexcept;

    ControlState state() const noexcept { return state_; }
    std::uint64_t generation() const noexcept { return generation_; }
    bool joystickRearmRequired() const noexcept
    {
        return joystick_rearm_required_;
    }
    const StateMachineConfig& config() const noexcept { return config_; }

private:
    FsmOutput makeOutput() const noexcept;
    FsmOutput transitionTo(ControlState next) noexcept;
    FsmOutput stopToDisabled() noexcept;
    FsmOutput stopToFault() noexcept;
    FsmOutput stopForJoystickLoss() noexcept;
    bool shouldFault(const FsmInput& input) const noexcept;
    bool shouldStopForJoystickLoss(const FsmInput& input) const noexcept;
    bool poweredTransitionPermitted(const FsmInput& input) const noexcept;
    void updateJoystickRearm(const FsmInput& input) noexcept;

    StateMachineConfig config_{};
    ControlState state_{ControlState::PRONE_DISABLED};
    std::uint64_t generation_{1U};
    bool joystick_rearm_required_{false};
};

}  // namespace quadruped_fsm

#endif  // QUADRUPED_FSM_CONTROL_STATE_MACHINE_H

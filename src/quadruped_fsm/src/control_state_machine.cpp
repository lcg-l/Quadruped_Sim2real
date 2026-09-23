#include "quadruped_fsm/control_state_machine.h"

namespace quadruped_fsm
{

namespace
{

void synchronizeAliases(FsmOutput& output) noexcept
{
    output.request_hardware_stop = output.request_stop;
    output.zero_velocity_command = output.zero_velocity;
}

}  // namespace

const char* controlStateName(const ControlState state) noexcept
{
    switch (state) {
        case ControlState::PRONE_DISABLED: return "IDLE";
        case ControlState::PRONE_ENABLED: return "SIT";
        case ControlState::STANDING_UP: return "STAND_TRANSITION";
        case ControlState::STAND_HOLD: return "STAND";
        case ControlState::RL_ACTIVE: return "RUN";
        case ControlState::LYING_DOWN: return "SIT_TRANSITION";
        case ControlState::FAULT_STOP: return "FAULT_STOP";
    }
    return "UNKNOWN";
}

const char* controlEventName(const ControlEvent event) noexcept
{
    switch (event) {
        case ControlEvent::NONE: return "NONE";
        case ControlEvent::ENABLE_REQUEST: return "ENABLE_REQUEST";
        case ControlEvent::DISABLE_REQUEST: return "DISABLE_REQUEST";
        case ControlEvent::TOGGLE_STAND_REQUEST: return "TOGGLE_STAND_REQUEST";
        case ControlEvent::TOGGLE_RL_REQUEST: return "TOGGLE_RL_REQUEST";
        case ControlEvent::EMERGENCY_STOP: return "EMERGENCY_STOP";
        case ControlEvent::HARDWARE_FAULT: return "HARDWARE_FAULT";
        case ControlEvent::STAND_REQUEST: return "STAND_REQUEST";
        case ControlEvent::SIT_REQUEST: return "SIT_REQUEST";
        case ControlEvent::TOGGLE_RUN_REQUEST: return "TOGGLE_RUN_REQUEST";
    }
    return "UNKNOWN";
}

const char* poseTargetName(const PoseTarget target) noexcept
{
    switch (target) {
        case PoseTarget::NONE: return "NONE";
        case PoseTarget::STAND: return "STAND";
        case PoseTarget::PRONE: return "PRONE";
    }
    return "UNKNOWN";
}

ControlStateMachine::ControlStateMachine(const StateMachineConfig& config) noexcept
    : config_(config),
      // A reference-project Start/RB command may be the first valid joystick
      // frame after startup.  A neutral rearm is still required after a
      // stream timeout, but startup itself does not manufacture a fault.
      joystick_rearm_required_(false)
{
}

FsmOutput ControlStateMachine::makeOutput() const noexcept
{
    FsmOutput output{};
    output.state = state_;
    output.generation = generation_;
    output.accept_policy_action = (state_ == ControlState::RL_ACTIVE);
    output.zero_velocity = !output.accept_policy_action;
    output.joystick_rearm_required = joystick_rearm_required_;
    synchronizeAliases(output);
    return output;
}

FsmOutput ControlStateMachine::transitionTo(const ControlState next) noexcept
{
    const ControlState previous = state_;
    const bool changed = previous != next;
    if (changed) {
        state_ = next;
        ++generation_;
    }

    FsmOutput output = makeOutput();
    output.state_changed = changed;
    // Entering or leaving RL invalidates the policy history and any action
    // that may be in flight in another thread.
    output.reset_policy_context = changed &&
        ((previous == ControlState::RL_ACTIVE) || (next == ControlState::RL_ACTIVE));

    if (changed && next == ControlState::STANDING_UP) {
        output.start_pose_interpolation = true;
        output.pose_target = PoseTarget::STAND;
    } else if (changed && next == ControlState::LYING_DOWN) {
        output.start_pose_interpolation = true;
        output.pose_target = PoseTarget::PRONE;
    }

    if (changed && next == ControlState::PRONE_ENABLED && previous == ControlState::PRONE_DISABLED) {
        output.request_hardware_enable = true;
        output.capture_current_pose = true;
    }
    synchronizeAliases(output);
    return output;
}

FsmOutput ControlStateMachine::stopToDisabled() noexcept
{
    // A hardware fault is latched.  A later Back/Center cannot silently
    // convert it into a recoverable enabled state.
    if (state_ == ControlState::FAULT_STOP) {
        FsmOutput output = makeOutput();
        ++generation_;
        output.generation = generation_;
        output.request_stop = true;
        output.zero_velocity = true;
        output.reset_policy_context = true;
        synchronizeAliases(output);
        return output;
    }

    const ControlState previous = state_;
    state_ = ControlState::PRONE_DISABLED;
    ++generation_;

    FsmOutput output = makeOutput();
    output.state_changed = previous != state_;
    output.request_stop = true;
    output.zero_velocity = true;
    output.reset_policy_context = previous == ControlState::RL_ACTIVE;
    synchronizeAliases(output);
    return output;
}

FsmOutput ControlStateMachine::stopToFault() noexcept
{
    const ControlState previous = state_;
    state_ = ControlState::FAULT_STOP;
    ++generation_;

    FsmOutput output = makeOutput();
    output.state_changed = previous != state_;
    output.request_stop = true;
    output.zero_velocity = true;
    output.reset_policy_context = (previous == ControlState::RL_ACTIVE);
    synchronizeAliases(output);
    return output;
}

FsmOutput ControlStateMachine::stopForJoystickLoss() noexcept
{
    joystick_rearm_required_ = true;
    return stopToDisabled();
}

bool ControlStateMachine::shouldFault(const FsmInput& input) const noexcept
{
    if (state_ == ControlState::PRONE_DISABLED || state_ == ControlState::FAULT_STOP) {
        return false;
    }
    return !input.actuation_permitted || !input.motor_feedback_healthy ||
           !input.imu_healthy;
}

bool ControlStateMachine::shouldStopForJoystickLoss(
    const FsmInput& input) const noexcept
{
    if (!config_.stop_on_joystick_loss ||
        state_ == ControlState::PRONE_DISABLED ||
        state_ == ControlState::FAULT_STOP) {
        return false;
    }
    return !input.joystick_fresh;
}

void ControlStateMachine::updateJoystickRearm(
    const FsmInput& input) noexcept
{
    if (state_ == ControlState::PRONE_DISABLED &&
        joystick_rearm_required_ && input.joystick_fresh &&
        input.joystick_neutral) {
        joystick_rearm_required_ = false;
    }
}

bool ControlStateMachine::poweredTransitionPermitted(
    const FsmInput& input) const noexcept
{
    return input.actuation_permitted && input.motor_feedback_healthy &&
           (!config_.require_healthy_imu_for_enable || input.imu_healthy) &&
           (!config_.require_fresh_joystick_for_enable || input.joystick_fresh) &&
           !joystick_rearm_required_;
}

FsmOutput ControlStateMachine::handle(const ControlEvent event, const FsmInput& input) noexcept
{
    // A health failure has priority over ordinary user requests whenever the
    // robot is powered.  PRONE_DISABLED is allowed to wait for healthy
    // feedback before accepting a new enable chord.
    if (shouldFault(input)) {
        return stopToFault();
    }
    if (shouldStopForJoystickLoss(input)) {
        return stopForJoystickLoss();
    }
    updateJoystickRearm(input);

    switch (event) {
        case ControlEvent::NONE:
            return makeOutput();

        case ControlEvent::HARDWARE_FAULT:
            return stopToFault();

        case ControlEvent::EMERGENCY_STOP:
        case ControlEvent::DISABLE_REQUEST:
            return stopToDisabled();

        case ControlEvent::ENABLE_REQUEST:
            if (state_ == ControlState::PRONE_DISABLED &&
                poweredTransitionPermitted(input)) {
                return transitionTo(ControlState::PRONE_ENABLED);
            }
            return makeOutput();

        case ControlEvent::STAND_REQUEST:
            // STAND is a reference-project level command.  It is accepted
            // from IDLE, SIT, and RUN, while a repeated held Start is a
            // no-op once the transition has already begun.
            if (state_ != ControlState::FAULT_STOP &&
                state_ != ControlState::STANDING_UP &&
                state_ != ControlState::STAND_HOLD &&
                poweredTransitionPermitted(input)) {
                return transitionTo(ControlState::STANDING_UP);
            }
            return makeOutput();

        case ControlEvent::SIT_REQUEST:
            if (state_ != ControlState::FAULT_STOP &&
                state_ != ControlState::LYING_DOWN &&
                state_ != ControlState::PRONE_ENABLED &&
                poweredTransitionPermitted(input)) {
                return transitionTo(ControlState::LYING_DOWN);
            }
            return makeOutput();

        case ControlEvent::TOGGLE_RUN_REQUEST:
            if ((state_ == ControlState::STAND_HOLD ||
                 state_ == ControlState::STANDING_UP) &&
                poweredTransitionPermitted(input)) {
                return transitionTo(ControlState::RL_ACTIVE);
            }
            if (state_ == ControlState::RL_ACTIVE &&
                poweredTransitionPermitted(input)) {
                return transitionTo(ControlState::STANDING_UP);
            }
            return makeOutput();

        case ControlEvent::TOGGLE_STAND_REQUEST:
            if (state_ == ControlState::PRONE_ENABLED &&
                poweredTransitionPermitted(input)) {
                return transitionTo(ControlState::STANDING_UP);
            }
            if (state_ == ControlState::STAND_HOLD &&
                poweredTransitionPermitted(input)) {
                return transitionTo(ControlState::LYING_DOWN);
            }
            // In particular, B in RL_ACTIVE is deliberately ignored; the
            // operator must leave RL first and only then request lying down.
            return makeOutput();

        case ControlEvent::TOGGLE_RL_REQUEST:
            if (state_ == ControlState::STAND_HOLD &&
                poweredTransitionPermitted(input)) {
                return transitionTo(ControlState::RL_ACTIVE);
            }
            if (state_ == ControlState::RL_ACTIVE &&
                poweredTransitionPermitted(input)) {
                return transitionTo(ControlState::STAND_HOLD);
            }
            return makeOutput();
    }

    return makeOutput();
}

FsmOutput ControlStateMachine::update(const FsmInput& input) noexcept
{
    if (shouldFault(input)) {
        return stopToFault();
    }
    if (shouldStopForJoystickLoss(input)) {
        return stopForJoystickLoss();
    }
    updateJoystickRearm(input);

    if (state_ == ControlState::STANDING_UP && input.interpolation_finished) {
        return transitionTo(ControlState::STAND_HOLD);
    }
    if (state_ == ControlState::LYING_DOWN && input.interpolation_finished) {
        return transitionTo(ControlState::PRONE_ENABLED);
    }
    return makeOutput();
}

}  // namespace quadruped_fsm

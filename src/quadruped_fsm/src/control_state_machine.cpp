#include "quadruped_fsm/control_state_machine.h"

namespace quadruped_fsm
{

namespace
{
constexpr double kFlipRequestSeconds = 5.0;
}

const char* controlStateName(const ControlState state) noexcept
{
    switch (state) {
        case ControlState::PRONE_DISABLED: return "IDLE";
        case ControlState::PRONE_ENABLED: return "SIT";
        case ControlState::STANDING_UP: return "STAND_TRANSITION";
        case ControlState::STAND_HOLD: return "STAND";
        case ControlState::RL_ACTIVE: return "TROT";
        case ControlState::GET_UP_ACTIVE: return "GET_UP";
        case ControlState::HANDSTAND_ACTIVE: return "HANDSTAND";
        case ControlState::INVERTED_ACTIVE: return "INVERTED";
        case ControlState::ROLL_LEFT_ACTIVE: return "ROLL_LEFT";
        case ControlState::ROLL_RIGHT_ACTIVE: return "ROLL_RIGHT";
        case ControlState::LYING_DOWN: return "SIT_TRANSITION";
        case ControlState::FAULT_STOP: return "FAULT_STOP";
        case ControlState::FLIP_ACTIVE: return "FLIP";
    }
    return "UNKNOWN";
}

const char* controlEventName(const ControlEvent event) noexcept
{
    switch (event) {
        case ControlEvent::FRONT_FLIP_REQUEST: return "FRONT_FLIP_REQUEST";
        case ControlEvent::LEFT_FLIP_REQUEST: return "LEFT_FLIP_REQUEST";
        case ControlEvent::RIGHT_FLIP_REQUEST: return "RIGHT_FLIP_REQUEST";
        case ControlEvent::BACK_FLIP_REQUEST: return "BACK_FLIP_REQUEST";
        case ControlEvent::NONE: return "NONE";
        case ControlEvent::NORMAL_STOP_REQUEST: return "NORMAL_STOP_REQUEST";
        case ControlEvent::EMERGENCY_STOP: return "EMERGENCY_STOP";
        case ControlEvent::HARDWARE_FAULT: return "HARDWARE_FAULT";
        case ControlEvent::START_REQUEST: return "START_REQUEST";
        case ControlEvent::RB_REQUEST: return "RB_REQUEST";
        case ControlEvent::LB_REQUEST: return "LB_REQUEST";
        case ControlEvent::HANDSTAND_TOGGLE: return "HANDSTAND_TOGGLE";
        case ControlEvent::INVERTED_TOGGLE: return "INVERTED_TOGGLE";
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
    : config_(config)
{
}

FsmOutput ControlStateMachine::makeOutput() const noexcept
{
    FsmOutput output{};
    output.state = state_;
    output.generation = generation_;
    output.accept_policy_action = usesPolicy(state_);
    output.zero_velocity = !output.accept_policy_action || state_ == ControlState::HANDSTAND_ACTIVE ||
        state_ == ControlState::ROLL_LEFT_ACTIVE || state_ == ControlState::ROLL_RIGHT_ACTIVE;
    output.flip_motion_running = state_ == ControlState::FLIP_ACTIVE;
    return output;
}

FsmOutput ControlStateMachine::transitionTo(const ControlState next) noexcept
{
    const ControlState previous = state_;
    const bool changed = previous != next;
    if (changed) {
        if (next != ControlState::STANDING_UP) {
            return_after_flip_interpolation_ = false;
        }
        if (next != ControlState::STANDING_UP && next != ControlState::STAND_HOLD) {
            command_driven_stand_hold_ = false;
        }
        if (next != ControlState::STANDING_UP && next != ControlState::STAND_HOLD &&
            next != ControlState::FLIP_ACTIVE) {
            pending_flip_ = FlipMotion::NONE;
            flip_return_state_ = ControlState::PRONE_DISABLED;
        }
        state_ = next;
        ++generation_;
    }

    FsmOutput output = makeOutput();
    output.state_changed = changed;
    // 进入或退出 RL 会使策略历史及其他线程中尚未完成的动作失效。
    output.reset_policy_context = changed && (usesPolicy(previous) || usesPolicy(next));

    if (changed && next == ControlState::STANDING_UP) {
        output.start_pose_interpolation = true;
        output.pose_target = PoseTarget::STAND;
    } else if (changed && next == ControlState::LYING_DOWN) {
        output.start_pose_interpolation = true;
        output.pose_target = PoseTarget::PRONE;
    }

    return output;
}

FsmOutput ControlStateMachine::stopToDisabled() noexcept
{
    // 硬件故障会锁存。之后按 Back/Center 不能悄悄将其变为可恢复的使能状态。
    if (state_ == ControlState::FAULT_STOP) {
        FsmOutput output = makeOutput();
        ++generation_;
        output.generation = generation_;
        output.request_stop = true;
        output.zero_velocity = true;
        output.reset_policy_context = true;
        return output;
    }

    stop_after_sit_ = false;
    auto output = transitionTo(ControlState::PRONE_DISABLED);
    if (!output.state_changed) output.generation = ++generation_;
    output.request_stop = true;
    return output;
}

FsmOutput ControlStateMachine::stopToFault() noexcept
{
    stop_after_sit_ = false;
    auto output = transitionTo(ControlState::FAULT_STOP);
    if (!output.state_changed) output.generation = ++generation_;
    output.request_stop = true;
    return output;
}

FsmOutput ControlStateMachine::sitForJoystickLoss() noexcept
{
    stop_after_sit_ = true;
    return transitionTo(ControlState::LYING_DOWN);
}

FsmOutput ControlStateMachine::requestFlip(const FlipMotion motion,
                                          const FsmInput& input) noexcept
{
    const bool reuse_command_driven_stand =
        state_ == ControlState::STAND_HOLD && command_driven_stand_hold_;
    if ((state_ != ControlState::RL_ACTIVE && !reuse_command_driven_stand) ||
        !input.flip_permitted || !input.flip_prepare_permitted ||
        !input.joystick_fresh || input.robot_fallen) {
        return makeOutput();
    }
    pending_flip_ = motion;
    pending_flip_deadline_ = input.monotonic_seconds + kFlipRequestSeconds;
    flip_return_state_ = ControlState::RL_ACTIVE;
    if (reuse_command_driven_stand) {
        return makeOutput();
    }
    return transitionTo(ControlState::STANDING_UP);
}

FsmOutput ControlStateMachine::requestRoll(const ControlState roll_state,
                                           const FsmInput& input) noexcept
{
    const bool permitted = roll_state == ControlState::ROLL_LEFT_ACTIVE
        ? input.roll_left_permitted : input.roll_right_permitted;
    const bool standing_for_command =
        state_ == ControlState::STAND_HOLD && command_driven_stand_hold_;
    if ((state_ != ControlState::RL_ACTIVE && !standing_for_command) || !permitted ||
        !input.roll_start_permitted || !input.joystick_fresh || input.robot_fallen) {
        return makeOutput();
    }
    return transitionTo(roll_state);
}

FsmOutput ControlStateMachine::beginNormalStop(const FsmInput& input) noexcept
{
    if (state_ == ControlState::PRONE_DISABLED) return makeOutput();
    if (state_ == ControlState::FAULT_STOP) return makeOutput();
    if (!input.actuation_permitted || !input.motor_feedback_healthy || !input.imu_healthy) {
        return stopToFault();
    }
    stop_after_sit_ = true;
    return transitionTo(ControlState::LYING_DOWN);
}

bool ControlStateMachine::inFlipStance() const noexcept
{
    return !return_after_flip_interpolation_ &&
        flip_return_state_ != ControlState::PRONE_DISABLED &&
        (state_ == ControlState::STANDING_UP || state_ == ControlState::STAND_HOLD);
}

FsmOutput ControlStateMachine::beginEmergencyStop() noexcept
{
    if (state_ == ControlState::FAULT_STOP) return makeOutput();
    return stopToFault();
}

bool ControlStateMachine::shouldFault(const FsmInput& input) const noexcept
{
    if (state_ == ControlState::PRONE_DISABLED || state_ == ControlState::FAULT_STOP) {
        return false;
    }
    return !input.actuation_permitted || !input.motor_feedback_healthy ||
           !input.imu_healthy;
}

bool ControlStateMachine::shouldSitForJoystickLoss(
    const FsmInput& input) const noexcept
{
    if (!config_.sit_on_joystick_loss ||
        state_ == ControlState::PRONE_DISABLED ||
        state_ == ControlState::FAULT_STOP ||
        state_ == ControlState::GET_UP_ACTIVE) {
        return false;
    }
    if (return_after_flip_interpolation_) return false;
    if (state_ == ControlState::PRONE_ENABLED ||
        state_ == ControlState::LYING_DOWN ||
        state_ == ControlState::FLIP_ACTIVE ||
        state_ == ControlState::ROLL_LEFT_ACTIVE ||
        state_ == ControlState::ROLL_RIGHT_ACTIVE) {
        return false;  // 完成正在执行的有限动作后再进入停止流程。
    }
    return !input.joystick_fresh;
}

bool ControlStateMachine::poweredTransitionPermitted(
    const FsmInput& input) const noexcept
{
    return input.actuation_permitted && input.motor_feedback_healthy &&
           (!config_.require_healthy_imu_for_enable || input.imu_healthy) &&
           (!config_.require_fresh_joystick_for_enable || input.joystick_fresh) &&
           input.trot_permitted;
}

namespace
{

bool selectedPolicyPermitted(const ControlState state, const FsmInput& input) noexcept
{
    if (state == ControlState::INVERTED_ACTIVE) return input.inverted_permitted;
    if (state == ControlState::ROLL_LEFT_ACTIVE) return input.roll_left_permitted;
    if (state == ControlState::ROLL_RIGHT_ACTIVE) return input.roll_right_permitted;
    return input.trot_permitted;
}

bool handstandMustFault(const ControlState state, const FsmInput& input) noexcept
{
    return state == ControlState::HANDSTAND_ACTIVE && !input.handstand_permitted;
}

bool invertedMustFault(const ControlState state, const FsmInput& input) noexcept
{
    return state == ControlState::INVERTED_ACTIVE && !input.inverted_permitted;
}

bool postureInputLost(const ControlState state, const FsmInput& input) noexcept
{
    return (state == ControlState::HANDSTAND_ACTIVE ||
            state == ControlState::INVERTED_ACTIVE) && !input.joystick_fresh;
}

}  // namespace

FsmOutput ControlStateMachine::handle(const ControlEvent event, const FsmInput& input) noexcept
{
    if (event == ControlEvent::HARDWARE_FAULT) {
        return stopToFault();
    }
    if (event == ControlEvent::EMERGENCY_STOP) return beginEmergencyStop();
    if (event == ControlEvent::NORMAL_STOP_REQUEST) return beginNormalStop(input);
    // 机器人带电时，健康故障优先于普通操作请求。PRONE_DISABLED 可等待反馈恢复健康后再接受使能组合键。
    if (shouldFault(input)) {
        return stopToFault();
    }
    if (handstandMustFault(state_, input) || invertedMustFault(state_, input)) {
        return stopToFault();
    }
    if (postureInputLost(state_, input)) return beginNormalStop(input);
    if (state_ == ControlState::RL_ACTIVE && input.robot_fallen) {
        return input.get_up_permitted
            ? transitionTo(ControlState::GET_UP_ACTIVE) : stopToFault();
    }
    if (state_ == ControlState::STAND_HOLD && command_driven_stand_hold_ &&
        input.robot_fallen) {
        return input.get_up_permitted
            ? transitionTo(ControlState::GET_UP_ACTIVE) : stopToFault();
    }
    if (state_ == ControlState::FLIP_ACTIVE) {
        return makeOutput();
    }
    if (state_ == ControlState::ROLL_LEFT_ACTIVE ||
        state_ == ControlState::ROLL_RIGHT_ACTIVE) {
        return makeOutput();
    }
    if (inFlipStance() && !input.flip_permitted) return stopToFault();
    if (inFlipStance() && input.robot_fallen) {
        return transitionTo(ControlState::RL_ACTIVE);
    }
    if (inFlipStance() && !input.flip_pose_safe) {
        return transitionTo(ControlState::RL_ACTIVE);
    }
    if (inFlipStance()) return makeOutput();
    if (return_after_flip_interpolation_) return makeOutput();
    if (shouldSitForJoystickLoss(input)) {
        return sitForJoystickLoss();
    }
    if (state_ == ControlState::STAND_HOLD && command_driven_stand_hold_ &&
        input.locomotion_requested && input.trot_permitted &&
        event == ControlEvent::NONE) {
        return transitionTo(ControlState::RL_ACTIVE);
    }

    if (state_ == ControlState::GET_UP_ACTIVE &&
        event != ControlEvent::NORMAL_STOP_REQUEST &&
        event != ControlEvent::EMERGENCY_STOP &&
        event != ControlEvent::HARDWARE_FAULT) {
        return makeOutput();
    }
    if (state_ == ControlState::HANDSTAND_ACTIVE && event != ControlEvent::HANDSTAND_TOGGLE) {
        return makeOutput();
    }
    if (state_ == ControlState::INVERTED_ACTIVE && event != ControlEvent::INVERTED_TOGGLE) {
        return makeOutput();
    }
    switch (event) {
        case ControlEvent::FRONT_FLIP_REQUEST:
            return requestFlip(FlipMotion::FRONT, input);
        case ControlEvent::LEFT_FLIP_REQUEST:
            return requestFlip(FlipMotion::LEFT, input);
        case ControlEvent::RIGHT_FLIP_REQUEST:
            return requestFlip(FlipMotion::RIGHT, input);
        case ControlEvent::BACK_FLIP_REQUEST:
            return requestFlip(FlipMotion::BACK, input);
        case ControlEvent::NONE:
            return makeOutput();

        case ControlEvent::HARDWARE_FAULT:
            return stopToFault();

        case ControlEvent::EMERGENCY_STOP:
            return beginEmergencyStop();
        case ControlEvent::NORMAL_STOP_REQUEST:
            return beginNormalStop(input);

        case ControlEvent::START_REQUEST:
            if (state_ == ControlState::PRONE_DISABLED && poweredTransitionPermitted(input)) {
                return transitionTo(ControlState::STANDING_UP);
            }
            return makeOutput();

        case ControlEvent::RB_REQUEST:
            return requestRoll(ControlState::ROLL_RIGHT_ACTIVE, input);

        case ControlEvent::HANDSTAND_TOGGLE:
            if (state_ == ControlState::HANDSTAND_ACTIVE) {
                return input.trot_permitted
                    ? transitionTo(ControlState::RL_ACTIVE) : stopToFault();
            }
            if ((state_ == ControlState::RL_ACTIVE ||
                 (state_ == ControlState::STAND_HOLD && command_driven_stand_hold_)) &&
                input.joystick_fresh && input.handstand_permitted &&
                input.handstand_entry_ready && !input.robot_fallen &&
                selectedPolicyPermitted(state_, input)) {
                return transitionTo(ControlState::HANDSTAND_ACTIVE);
            }
            return makeOutput();

        case ControlEvent::INVERTED_TOGGLE:
            if (state_ == ControlState::INVERTED_ACTIVE) {
                return input.trot_permitted
                    ? transitionTo(ControlState::RL_ACTIVE) : stopToFault();
            }
            if ((state_ == ControlState::RL_ACTIVE ||
                 (state_ == ControlState::STAND_HOLD && command_driven_stand_hold_)) &&
                input.joystick_fresh && input.inverted_permitted &&
                input.inverted_entry_ready && !input.robot_fallen &&
                selectedPolicyPermitted(state_, input)) {
                return transitionTo(ControlState::INVERTED_ACTIVE);
            }
            return makeOutput();

        case ControlEvent::LB_REQUEST:
            return requestRoll(ControlState::ROLL_LEFT_ACTIVE, input);

    }

    return makeOutput();
}

FsmOutput ControlStateMachine::updateRoll(const FsmInput& input) noexcept
{
    const bool permitted = state_ == ControlState::ROLL_LEFT_ACTIVE
        ? input.roll_left_permitted : input.roll_right_permitted;
    if (!permitted || input.roll_execution_expired) {
        return stopToFault();
    }
    if (input.roll_final_sent_at <= 0.0) return makeOutput();
    return transitionTo(ControlState::RL_ACTIVE);
}

FsmOutput ControlStateMachine::updateFlip(const FsmInput& input) noexcept
{
    const char* fault = nullptr;
    if (!input.flip_permitted) {
        fault = "Tracking permission lost";
    } else if (input.flip_execution_expired) {
        fault = "Tracking reference send timed out";
    }
    if (fault != nullptr) {
        auto output = stopToFault();
        output.flip_fault_reason = fault;
        return output;
    }
    if (input.flip_final_sent_at <= 0.0) return makeOutput();

    FsmOutput output{};
    if (input.robot_fallen) {
        output = transitionTo(ControlState::RL_ACTIVE);
    } else {
        return_after_flip_interpolation_ = true;
        output = transitionTo(ControlState::STANDING_UP);
    }
    output.flip_motion_finished = true;
    return output;
}

FsmOutput ControlStateMachine::update(const FsmInput& input) noexcept
{
    if (shouldFault(input)) {
        return stopToFault();
    }
    if (handstandMustFault(state_, input) || invertedMustFault(state_, input)) {
        return stopToFault();
    }
    if (postureInputLost(state_, input)) return beginNormalStop(input);
    if (state_ == ControlState::RL_ACTIVE && input.robot_fallen) {
        return input.get_up_permitted
            ? transitionTo(ControlState::GET_UP_ACTIVE) : stopToFault();
    }
    if (state_ == ControlState::STAND_HOLD && command_driven_stand_hold_ &&
        input.robot_fallen) {
        return input.get_up_permitted
            ? transitionTo(ControlState::GET_UP_ACTIVE) : stopToFault();
    }
    if (state_ == ControlState::GET_UP_ACTIVE) {
        if (!input.get_up_permitted) return stopToFault();
        if (input.robot_upright) {
            return input.trot_permitted
                ? transitionTo(ControlState::RL_ACTIVE) : stopToFault();
        }
        return makeOutput();
    }
    if (state_ == ControlState::STANDING_UP &&
        flip_return_state_ == ControlState::PRONE_DISABLED && !input.trot_permitted) {
        stop_after_sit_ = true;
        return transitionTo(ControlState::LYING_DOWN);
    }
    if (state_ == ControlState::RL_ACTIVE && !input.trot_permitted) {
        stop_after_sit_ = true;
        return transitionTo(ControlState::LYING_DOWN);
    }
    if (state_ == ControlState::STAND_HOLD && command_driven_stand_hold_ &&
        !input.trot_permitted) {
        stop_after_sit_ = true;
        return transitionTo(ControlState::LYING_DOWN);
    }
    if (state_ == ControlState::FLIP_ACTIVE) {
        return updateFlip(input);
    }
    if (state_ == ControlState::ROLL_LEFT_ACTIVE ||
        state_ == ControlState::ROLL_RIGHT_ACTIVE) {
        return updateRoll(input);
    }
    if (return_after_flip_interpolation_ && input.robot_fallen) {
        return transitionTo(ControlState::RL_ACTIVE);
    }
    if (inFlipStance() && !input.flip_permitted) return stopToFault();
    if (inFlipStance() && input.robot_fallen) {
        return transitionTo(ControlState::RL_ACTIVE);
    }
    if (inFlipStance() && !input.flip_pose_safe) {
        return transitionTo(ControlState::RL_ACTIVE);
    }
    const bool request_expired = pending_flip_ != FlipMotion::NONE &&
        input.monotonic_seconds >= pending_flip_deadline_;
    if (request_expired || !input.flip_permitted) {
        pending_flip_ = FlipMotion::NONE;
    }
    if (shouldSitForJoystickLoss(input)) {
        return sitForJoystickLoss();
    }
    if (state_ == ControlState::STAND_HOLD && command_driven_stand_hold_ &&
        input.locomotion_requested && input.trot_permitted) {
        return transitionTo(ControlState::RL_ACTIVE);
    }

    if (state_ == ControlState::STANDING_UP && input.interpolation_finished) {
        if (return_after_flip_interpolation_) {
            return_after_flip_interpolation_ = false;
            pending_flip_ = FlipMotion::NONE;
            flip_return_state_ = ControlState::PRONE_DISABLED;
            if (input.locomotion_requested) {
                return transitionTo(ControlState::RL_ACTIVE);
            }
            command_driven_stand_hold_ = true;
            return transitionTo(ControlState::STAND_HOLD);
        }
        const bool flip_preparation =
            flip_return_state_ != ControlState::PRONE_DISABLED &&
            pending_flip_ != FlipMotion::NONE;
        if (flip_preparation) {
            return transitionTo(ControlState::STAND_HOLD);
        }
        if (input.locomotion_requested) {
            return transitionTo(ControlState::RL_ACTIVE);
        }
        command_driven_stand_hold_ = true;
        auto output = transitionTo(ControlState::STAND_HOLD);
        output.flip_request_expired = request_expired;
        return output;
    }
    if (state_ == ControlState::STAND_HOLD && pending_flip_ == FlipMotion::NONE) {
        if (command_driven_stand_hold_ && !input.locomotion_requested) {
            return makeOutput();
        }
        auto output = transitionTo(ControlState::RL_ACTIVE);
        output.flip_request_expired = request_expired;
        return output;
    }
    if (state_ == ControlState::STAND_HOLD && pending_flip_ != FlipMotion::NONE &&
        input.flip_start_permitted && !input.robot_fallen) {
        const FlipMotion motion = pending_flip_;
        pending_flip_ = FlipMotion::NONE;
        auto output = transitionTo(ControlState::FLIP_ACTIVE);
        output.flip_motion = motion;
        return output;
    }
    if (state_ == ControlState::LYING_DOWN && input.interpolation_finished) {
        if (stop_after_sit_) {
            stop_after_sit_ = false;
            return stopToDisabled();
        }
        return transitionTo(ControlState::PRONE_ENABLED);
    }
    auto output = makeOutput();
    output.flip_request_expired = request_expired;
    return output;
}

}  // 命名空间结束：quadruped_fsm

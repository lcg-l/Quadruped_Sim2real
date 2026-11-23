#include "quadruped_fsm/control_state_machine.h"

namespace quadruped_fsm
{

namespace
{
constexpr double kFlipRequestSeconds = 5.0;
constexpr double kFlipRecoverySeconds = 2.0;
constexpr double kFlipStableSeconds = 0.35;
constexpr double kFlipStableMaxSampleGap = 0.10;
}

const char* controlStateName(const ControlState state) noexcept
{
    switch (state) {
        case ControlState::PRONE_DISABLED: return "IDLE";
        case ControlState::PRONE_ENABLED: return "SIT";
        case ControlState::STANDING_UP: return "STAND_TRANSITION";
        case ControlState::STAND_HOLD: return "STAND";
        case ControlState::RL_ACTIVE: return "TROT";
        case ControlState::RUN_ACTIVE: return "RUN";
        case ControlState::GET_UP_ACTIVE: return "GET_UP";
        case ControlState::HANDSTAND_ACTIVE: return "HANDSTAND";
        case ControlState::INVERTED_ACTIVE: return "INVERTED";
        case ControlState::LYING_DOWN: return "SIT_TRANSITION";
        case ControlState::FAULT_STOP: return "FAULT_STOP";
        case ControlState::FLIP_ACTIVE: return "FLIP";
        case ControlState::FAULT_SITTING: return "FAULT_SIT";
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
    output.zero_velocity = !output.accept_policy_action || state_ == ControlState::HANDSTAND_ACTIVE;
    output.flip_motion_running = state_ == ControlState::FLIP_ACTIVE;
    return output;
}

FsmOutput ControlStateMachine::transitionTo(const ControlState next) noexcept
{
    const ControlState previous = state_;
    const bool changed = previous != next;
    if (changed) {
        if (previous == ControlState::FLIP_ACTIVE) {
            sit_after_flip_ = false;
            flip_final_sent_at_ = 0.0;
            flip_stable_since_ = 0.0;
            flip_last_stable_at_ = 0.0;
        }
        if (next != ControlState::STANDING_UP && next != ControlState::STAND_HOLD &&
            next != ControlState::FLIP_ACTIVE) {
            pending_flip_ = FlipMotion::NONE;
            flip_return_state_ = ControlState::PRONE_DISABLED;
        }
        if (next == ControlState::GET_UP_ACTIVE &&
            (previous == ControlState::RL_ACTIVE || previous == ControlState::RUN_ACTIVE)) {
            get_up_return_state_ = previous;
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
    } else if (changed && (next == ControlState::LYING_DOWN ||
                           next == ControlState::FAULT_SITTING)) {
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
    get_up_return_state_ = ControlState::RL_ACTIVE;
    auto output = transitionTo(ControlState::PRONE_DISABLED);
    if (!output.state_changed) output.generation = ++generation_;
    output.request_stop = true;
    return output;
}

FsmOutput ControlStateMachine::stopToFault() noexcept
{
    stop_after_sit_ = false;
    get_up_return_state_ = ControlState::RL_ACTIVE;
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
    if (!input.flip_permitted || !input.flip_prepare_permitted ||
        !input.joystick_fresh || input.robot_fallen) {
        return makeOutput();
    }
    const bool from_locomotion = state_ == ControlState::RL_ACTIVE || state_ == ControlState::RUN_ACTIVE;
    if (!from_locomotion && flip_return_state_ == ControlState::PRONE_DISABLED) {
        return makeOutput();
    }
    pending_flip_ = motion;
    pending_flip_deadline_ = input.monotonic_seconds + kFlipRequestSeconds;
    if (!from_locomotion) return makeOutput();
    flip_return_state_ = state_;
    return transitionTo(ControlState::STANDING_UP);
}

FsmOutput ControlStateMachine::beginNormalStop(const FsmInput& input) noexcept
{
    if (state_ == ControlState::PRONE_DISABLED) return makeOutput();
    if (state_ == ControlState::FAULT_STOP || state_ == ControlState::FAULT_SITTING) {
        return makeOutput();
    }
    if (!input.actuation_permitted || !input.motor_feedback_healthy || !input.imu_healthy) {
        return stopToFault();
    }
    if (state_ == ControlState::FLIP_ACTIVE) {
        sit_after_flip_ = true;
        return makeOutput();
    }
    if (state_ == ControlState::HANDSTAND_ACTIVE && !input.controlled_stop_permitted) {
        return stopToFault();
    }
    if (inFlipStance() && (!input.controlled_stop_permitted || input.robot_fallen)) {
        return stopToFault();
    }
    stop_after_sit_ = true;
    return transitionTo(ControlState::LYING_DOWN);
}

bool ControlStateMachine::inFlipStance() const noexcept
{
    return flip_return_state_ != ControlState::PRONE_DISABLED &&
        (state_ == ControlState::STANDING_UP || state_ == ControlState::STAND_HOLD);
}

FsmOutput ControlStateMachine::beginEmergencyStop(const FsmInput& input) noexcept
{
    if (state_ == ControlState::FAULT_STOP || state_ == ControlState::FAULT_SITTING) {
        return makeOutput();
    }
    if (state_ != ControlState::PRONE_DISABLED && input.controlled_stop_permitted &&
        input.actuation_permitted && input.motor_feedback_healthy && input.imu_healthy &&
        state_ != ControlState::FLIP_ACTIVE) {
        stop_after_sit_ = true;
        return transitionTo(ControlState::FAULT_SITTING);
    }
    return stopToFault();
}

bool ControlStateMachine::shouldFault(const FsmInput& input) const noexcept
{
    if (state_ == ControlState::PRONE_DISABLED || state_ == ControlState::FAULT_STOP) {
        return false;
    }
    return !input.actuation_permitted || !input.motor_feedback_healthy ||
           !input.imu_healthy || (state_ == ControlState::HANDSTAND_ACTIVE && input.robot_fallen);
}

bool ControlStateMachine::shouldSitForJoystickLoss(
    const FsmInput& input) const noexcept
{
    if (!config_.sit_on_joystick_loss ||
        state_ == ControlState::PRONE_DISABLED ||
        state_ == ControlState::FAULT_STOP ||
        state_ == ControlState::FAULT_SITTING ||
        state_ == ControlState::GET_UP_ACTIVE) {
        return false;
    }
    if (state_ == ControlState::PRONE_ENABLED ||
        state_ == ControlState::LYING_DOWN ||
        state_ == ControlState::FLIP_ACTIVE) {
        return false;  // 完成正在执行的轨迹；空翻结束后再进入停止流程。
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
    if (state == ControlState::RUN_ACTIVE) return input.run_permitted;
    if (state == ControlState::INVERTED_ACTIVE) return input.inverted_permitted;
    return input.trot_permitted;
}

bool handstandMustStop(const ControlState state, const FsmInput& input) noexcept
{
    return state == ControlState::HANDSTAND_ACTIVE &&
           (!input.joystick_fresh || !input.handstand_permitted);
}

bool invertedMustStop(const ControlState state, const FsmInput& input) noexcept
{
    return state == ControlState::INVERTED_ACTIVE &&
           (!input.joystick_fresh || !input.inverted_permitted);
}

}  // namespace

FsmOutput ControlStateMachine::handle(const ControlEvent event, const FsmInput& input) noexcept
{
    if (event == ControlEvent::HARDWARE_FAULT) {
        return stopToFault();
    }
    if (event == ControlEvent::EMERGENCY_STOP) return beginEmergencyStop(input);
    if (event == ControlEvent::NORMAL_STOP_REQUEST) return beginNormalStop(input);
    // 机器人带电时，健康故障优先于普通操作请求。PRONE_DISABLED 可等待反馈恢复健康后再接受使能组合键。
    if (shouldFault(input)) {
        return stopToFault();
    }
    if (handstandMustStop(state_, input)) {
        return beginNormalStop(input);
    }
    if (invertedMustStop(state_, input)) {
        return beginNormalStop(input);
    }
    if (!input.joystick_fresh || !input.flip_permitted) {
        pending_flip_ = FlipMotion::NONE;
    }
    if (state_ == ControlState::FLIP_ACTIVE) {
        if (!input.joystick_fresh) sit_after_flip_ = true;
        return makeOutput();
    }
    if (inFlipStance() && (!input.flip_pose_safe || input.robot_fallen || !input.joystick_fresh)) {
        return beginNormalStop(input);
    }
    if (shouldSitForJoystickLoss(input)) {
        return sitForJoystickLoss();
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
            return beginEmergencyStop(input);
        case ControlEvent::NORMAL_STOP_REQUEST:
            return beginNormalStop(input);

        case ControlEvent::START_REQUEST:
            if (state_ == ControlState::PRONE_DISABLED && poweredTransitionPermitted(input)) {
                return transitionTo(ControlState::STANDING_UP);
            }
            // RUN 中预留为自定义动作 3。动作未实现时保持 RUN，不打断策略。
            return makeOutput();

        case ControlEvent::RB_REQUEST:
            return makeOutput();

        case ControlEvent::HANDSTAND_TOGGLE:
            if (state_ == ControlState::HANDSTAND_ACTIVE) {
                return selectedPolicyPermitted(handstand_return_state_, input)
                    ? transitionTo(handstand_return_state_) : beginNormalStop(input);
            }
            if ((state_ == ControlState::RL_ACTIVE || state_ == ControlState::RUN_ACTIVE) &&
                input.joystick_fresh && input.handstand_entry_ready && input.handstand_permitted &&
                selectedPolicyPermitted(state_, input)) {
                handstand_return_state_ = state_;
                return transitionTo(ControlState::HANDSTAND_ACTIVE);
            }
            return makeOutput();

        case ControlEvent::INVERTED_TOGGLE:
            if (state_ == ControlState::INVERTED_ACTIVE) {
                return selectedPolicyPermitted(inverted_return_state_, input)
                    ? transitionTo(inverted_return_state_) : beginNormalStop(input);
            }
            if ((state_ == ControlState::RL_ACTIVE || state_ == ControlState::RUN_ACTIVE) &&
                input.joystick_fresh && input.inverted_entry_ready && input.inverted_permitted &&
                selectedPolicyPermitted(state_, input)) {
                inverted_return_state_ = state_;
                return transitionTo(ControlState::INVERTED_ACTIVE);
            }
            return makeOutput();

        case ControlEvent::LB_REQUEST:
            if (state_ == ControlState::STAND_HOLD && input.joystick_fresh) {
                pending_flip_ = FlipMotion::NONE;
                return input.flip_start_permitted && !input.robot_fallen &&
                       selectedPolicyPermitted(flip_return_state_, input)
                    ? transitionTo(flip_return_state_) : makeOutput();
            }
            if (state_ == ControlState::RL_ACTIVE) {
                return input.run_permitted ? transitionTo(ControlState::RUN_ACTIVE) : makeOutput();
            }
            if (state_ == ControlState::RUN_ACTIVE) {
                return input.trot_permitted ? transitionTo(ControlState::RL_ACTIVE) : makeOutput();
            }
            return makeOutput();

    }

    return makeOutput();
}

FsmOutput ControlStateMachine::updateFlip(const FsmInput& input) noexcept
{
    const double final_sent_at = flip_final_sent_at_ > 0.0
        ? flip_final_sent_at_ : input.flip_final_sent_at;
    const char* fault = nullptr;
    if (!input.flip_permitted) {
        fault = "Tracking permission lost";
    } else if (flip_final_sent_at_ == 0.0 && input.flip_execution_expired) {
        fault = "Tracking reference send timed out";
    } else if (final_sent_at > 0.0 &&
               input.monotonic_seconds >= final_sent_at + kFlipRecoverySeconds) {
        auto output = transitionTo(flip_return_state_);
        output.flip_fault_reason = "Tracking recovery timed out; returning to the pre-flip policy";
        return output;
    }
    if (fault != nullptr) {
        auto output = stopToFault();
        output.flip_fault_reason = fault;
        return output;
    }
    if (!input.joystick_fresh) sit_after_flip_ = true;
    if (flip_final_sent_at_ == 0.0) {
        if (final_sent_at <= 0.0) return makeOutput();
        flip_final_sent_at_ = final_sent_at;
        auto output = makeOutput();
        output.flip_motion_finished = true;
        return output;
    }

    const double feedback_at = input.flip_stable_feedback_at;
    if (!input.controlled_stop_permitted || feedback_at <= flip_final_sent_at_ ||
        input.monotonic_seconds - feedback_at > kFlipStableMaxSampleGap) {
        flip_stable_since_ = 0.0;
        flip_last_stable_at_ = 0.0;
        return makeOutput();
    }
    if (feedback_at <= flip_last_stable_at_) return makeOutput();
    if (flip_stable_since_ == 0.0 || feedback_at - flip_last_stable_at_ > kFlipStableMaxSampleGap) {
        flip_stable_since_ = feedback_at;
    }
    flip_last_stable_at_ = feedback_at;
    if (feedback_at - flip_stable_since_ < kFlipStableSeconds) return makeOutput();
    if (sit_after_flip_) {
        stop_after_sit_ = true;
        return transitionTo(ControlState::LYING_DOWN);
    }
    return transitionTo(flip_return_state_);
}

FsmOutput ControlStateMachine::update(const FsmInput& input) noexcept
{
    if (shouldFault(input)) {
        return stopToFault();
    }
    if (handstandMustStop(state_, input)) {
        return beginNormalStop(input);
    }
    if (state_ == ControlState::FAULT_SITTING && !input.controlled_stop_permitted) {
        return stopToFault();
    }
    if ((state_ == ControlState::RL_ACTIVE || state_ == ControlState::RUN_ACTIVE) &&
        input.robot_fallen && input.get_up_permitted) {
        return transitionTo(ControlState::GET_UP_ACTIVE);
    }
    if (state_ == ControlState::GET_UP_ACTIVE) {
        if (input.robot_upright) {
            const ControlState return_state = get_up_return_state_;
            if ((return_state == ControlState::RL_ACTIVE && input.trot_permitted) ||
                (return_state == ControlState::RUN_ACTIVE && input.run_permitted)) {
                return transitionTo(return_state);
            }
        }
        return makeOutput();
    }
    if (state_ == ControlState::STANDING_UP &&
        flip_return_state_ == ControlState::PRONE_DISABLED && !input.trot_permitted) {
        stop_after_sit_ = true;
        return transitionTo(ControlState::LYING_DOWN);
    }
    if ((state_ == ControlState::RL_ACTIVE || state_ == ControlState::RUN_ACTIVE ||
         state_ == ControlState::INVERTED_ACTIVE) &&
        !selectedPolicyPermitted(state_, input)) {
        stop_after_sit_ = true;
        return transitionTo(ControlState::LYING_DOWN);
    }
    if (state_ == ControlState::FLIP_ACTIVE) {
        return updateFlip(input);
    }
    if (inFlipStance() && (!input.flip_pose_safe || input.robot_fallen || !input.joystick_fresh)) {
        return beginNormalStop(input);
    }
    const bool request_expired = pending_flip_ != FlipMotion::NONE &&
        input.monotonic_seconds >= pending_flip_deadline_;
    if (request_expired || !input.flip_permitted || !input.joystick_fresh) {
        pending_flip_ = FlipMotion::NONE;
    }
    if (shouldSitForJoystickLoss(input)) {
        return sitForJoystickLoss();
    }

    if (state_ == ControlState::STANDING_UP && input.interpolation_finished) {
        auto output = transitionTo(flip_return_state_ == ControlState::PRONE_DISABLED
            ? ControlState::RL_ACTIVE : ControlState::STAND_HOLD);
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
    if (state_ == ControlState::FAULT_SITTING && input.interpolation_finished) {
        stop_after_sit_ = false;
        return stopToFault();
    }
    auto output = makeOutput();
    output.flip_request_expired = request_expired;
    return output;
}

}  // 命名空间结束：quadruped_fsm

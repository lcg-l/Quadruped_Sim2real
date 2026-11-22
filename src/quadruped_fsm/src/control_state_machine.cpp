#include "quadruped_fsm/control_state_machine.h"

namespace quadruped_fsm
{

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
    output.accept_policy_action = state_ == ControlState::RL_ACTIVE ||
        state_ == ControlState::RUN_ACTIVE || state_ == ControlState::GET_UP_ACTIVE;
    output.zero_velocity = !output.accept_policy_action;
    output.flip_motion_running = flip_motion_running_;
    return output;
}

FsmOutput ControlStateMachine::transitionTo(const ControlState next) noexcept
{
    const ControlState previous = state_;
    const bool changed = previous != next;
    if (changed) {
        if (next == ControlState::FLIP_ACTIVE) {
            sit_after_flip_ = false;
            flip_motion_running_ = false;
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
    output.reset_policy_context = changed &&
        ((previous == ControlState::RL_ACTIVE || previous == ControlState::RUN_ACTIVE ||
          previous == ControlState::GET_UP_ACTIVE) ||
         (next == ControlState::RL_ACTIVE || next == ControlState::RUN_ACTIVE ||
          next == ControlState::GET_UP_ACTIVE));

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

    const ControlState previous = state_;
    flip_motion_running_ = false;
    sit_after_flip_ = false;
    stop_after_sit_ = false;
    get_up_return_state_ = ControlState::RL_ACTIVE;
    state_ = ControlState::PRONE_DISABLED;
    ++generation_;

    FsmOutput output = makeOutput();
    output.state_changed = previous != state_;
    output.request_stop = true;
    output.zero_velocity = true;
    output.reset_policy_context = previous == ControlState::RL_ACTIVE || previous == ControlState::RUN_ACTIVE;
    return output;
}

FsmOutput ControlStateMachine::stopToFault() noexcept
{
    const ControlState previous = state_;
    flip_motion_running_ = false;
    sit_after_flip_ = false;
    stop_after_sit_ = false;
    get_up_return_state_ = ControlState::RL_ACTIVE;
    state_ = ControlState::FAULT_STOP;
    ++generation_;

    FsmOutput output = makeOutput();
    output.state_changed = previous != state_;
    output.request_stop = true;
    output.zero_velocity = true;
    output.reset_policy_context = previous == ControlState::RL_ACTIVE || previous == ControlState::RUN_ACTIVE;
    return output;
}

FsmOutput ControlStateMachine::sitForJoystickLoss() noexcept
{
    stop_after_sit_ = true;
    return transitionTo(ControlState::LYING_DOWN);
}

FsmOutput ControlStateMachine::startFlip(const ControlEvent event,
                                         const FsmInput& input) noexcept
{
    if ((state_ != ControlState::RL_ACTIVE && state_ != ControlState::RUN_ACTIVE) || !poweredTransitionPermitted(input)) {
        return makeOutput();
    }
    auto output = transitionTo(ControlState::FLIP_ACTIVE);
    switch (event) {
        case ControlEvent::FRONT_FLIP_REQUEST: output.flip_motion = FlipMotion::FRONT; break;
        case ControlEvent::LEFT_FLIP_REQUEST: output.flip_motion = FlipMotion::LEFT; break;
        case ControlEvent::RIGHT_FLIP_REQUEST: output.flip_motion = FlipMotion::RIGHT; break;
        case ControlEvent::BACK_FLIP_REQUEST: output.flip_motion = FlipMotion::BACK; break;
        default: return makeOutput();
    }
    flip_motion_running_ = true;
    output.flip_motion_running = true;
    return output;
}

FsmOutput ControlStateMachine::beginNormalStop(const FsmInput& input) noexcept
{
    if (state_ == ControlState::PRONE_DISABLED) return makeOutput();
    if (state_ == ControlState::FAULT_STOP || state_ == ControlState::FAULT_SITTING) {
        return makeOutput();
    }
    if (state_ == ControlState::FLIP_ACTIVE && flip_motion_running_) {
        sit_after_flip_ = true;
        return makeOutput();
    }
    if (!input.actuation_permitted || !input.motor_feedback_healthy || !input.imu_healthy) {
        return stopToFault();
    }
    stop_after_sit_ = true;
    return transitionTo(ControlState::LYING_DOWN);
}

FsmOutput ControlStateMachine::beginEmergencyStop(const FsmInput& input) noexcept
{
    if (state_ == ControlState::FAULT_STOP || state_ == ControlState::FAULT_SITTING) {
        return makeOutput();
    }
    if (state_ != ControlState::PRONE_DISABLED && input.controlled_stop_permitted &&
        input.actuation_permitted && input.motor_feedback_healthy && input.imu_healthy &&
        !(state_ == ControlState::FLIP_ACTIVE && flip_motion_running_)) {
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
           !input.imu_healthy;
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
        (state_ == ControlState::FLIP_ACTIVE && flip_motion_running_)) {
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
    return state == ControlState::RUN_ACTIVE ? input.run_permitted : input.trot_permitted;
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
    if (config_.sit_on_joystick_loss && state_ == ControlState::FLIP_ACTIVE &&
        flip_motion_running_ && !input.joystick_fresh) {
        sit_after_flip_ = true;
    }
    if (shouldSitForJoystickLoss(input)) {
        return sitForJoystickLoss();
    }

    // 空翻执行期间，仅停止或故障请求可以改变后续流程。
    if (state_ == ControlState::GET_UP_ACTIVE &&
        event != ControlEvent::NORMAL_STOP_REQUEST &&
        event != ControlEvent::EMERGENCY_STOP &&
        event != ControlEvent::HARDWARE_FAULT) {
        return makeOutput();
    }
    if (state_ == ControlState::FLIP_ACTIVE && flip_motion_running_ &&
        event != ControlEvent::NORMAL_STOP_REQUEST &&
        event != ControlEvent::EMERGENCY_STOP &&
        event != ControlEvent::HARDWARE_FAULT) {
        return makeOutput();
    }
    switch (event) {
        case ControlEvent::FRONT_FLIP_REQUEST:
        case ControlEvent::LEFT_FLIP_REQUEST:
        case ControlEvent::RIGHT_FLIP_REQUEST:
        case ControlEvent::BACK_FLIP_REQUEST:
            return startFlip(event, input);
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
            // RUN 中预留为自定义动作 2。
            return makeOutput();

        case ControlEvent::LB_REQUEST:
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

FsmOutput ControlStateMachine::update(const FsmInput& input) noexcept
{
    if (shouldFault(input)) {
        return stopToFault();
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
    if (state_ == ControlState::STANDING_UP && !input.trot_permitted) {
        stop_after_sit_ = true;
        return transitionTo(ControlState::LYING_DOWN);
    }
    if ((state_ == ControlState::RL_ACTIVE || state_ == ControlState::RUN_ACTIVE) &&
        !selectedPolicyPermitted(state_, input)) {
        stop_after_sit_ = true;
        return transitionTo(ControlState::LYING_DOWN);
    }
    if (state_ == ControlState::FLIP_ACTIVE && flip_motion_running_ &&
        !selectedPolicyPermitted(ControlState::RL_ACTIVE, input)) {
        sit_after_flip_ = true;
    }
    if (config_.sit_on_joystick_loss && state_ == ControlState::FLIP_ACTIVE &&
        flip_motion_running_ && !input.joystick_fresh) {
        sit_after_flip_ = true;
    }
    if (shouldSitForJoystickLoss(input)) {
        return sitForJoystickLoss();
    }

    if (state_ == ControlState::FLIP_ACTIVE && input.flip_finished) {
        flip_motion_running_ = false;
        const bool sit = sit_after_flip_;
        sit_after_flip_ = false;
        if (sit) stop_after_sit_ = true;
        auto output = transitionTo(sit ? ControlState::LYING_DOWN : ControlState::RL_ACTIVE);
        output.flip_motion_running = false;
        output.flip_motion_finished = true;
        return output;
    }
    if (state_ == ControlState::STANDING_UP && input.interpolation_finished) {
        return transitionTo(ControlState::RL_ACTIVE);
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
    return makeOutput();
}

}  // 命名空间结束：quadruped_fsm

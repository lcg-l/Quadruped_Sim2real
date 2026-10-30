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
        case ControlState::RL_ACTIVE: return "RUN";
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
        case ControlEvent::DISABLE_REQUEST: return "DISABLE_REQUEST";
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
    : config_(config)
{
}

FsmOutput ControlStateMachine::makeOutput() const noexcept
{
    FsmOutput output{};
    output.state = state_;
    output.generation = generation_;
    output.accept_policy_action = (state_ == ControlState::RL_ACTIVE);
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
        state_ = next;
        ++generation_;
    }

    FsmOutput output = makeOutput();
    output.state_changed = changed;
    // 进入或退出 RL 会使策略历史及其他线程中尚未完成的动作失效。
    output.reset_policy_context = changed &&
        ((previous == ControlState::RL_ACTIVE) || (next == ControlState::RL_ACTIVE));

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

    const ControlState previous = state_;
    state_ = ControlState::PRONE_DISABLED;
    ++generation_;

    FsmOutput output = makeOutput();
    output.state_changed = previous != state_;
    output.request_stop = true;
    output.zero_velocity = true;
    output.reset_policy_context = previous == ControlState::RL_ACTIVE;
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
    return output;
}

FsmOutput ControlStateMachine::sitForJoystickLoss() noexcept
{
    return transitionTo(ControlState::LYING_DOWN);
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
        state_ == ControlState::FAULT_STOP) {
        return false;
    }
    if (state_ == ControlState::PRONE_ENABLED ||
        state_ == ControlState::LYING_DOWN ||
        (state_ == ControlState::FLIP_ACTIVE && flip_motion_running_)) {
        return false;  // 完成正在执行的轨迹，并继续保持 SIT。
    }
    return !input.joystick_fresh;
}

bool ControlStateMachine::poweredTransitionPermitted(
    const FsmInput& input) const noexcept
{
    return input.actuation_permitted && input.motor_feedback_healthy &&
           (!config_.require_healthy_imu_for_enable || input.imu_healthy) &&
           (!config_.require_fresh_joystick_for_enable || input.joystick_fresh);
}

FsmOutput ControlStateMachine::handle(const ControlEvent event, const FsmInput& input) noexcept
{
    if (event == ControlEvent::HARDWARE_FAULT) {
        return stopToFault();
    }
    if (event == ControlEvent::EMERGENCY_STOP || event == ControlEvent::DISABLE_REQUEST) {
        return shouldFault(input) ? stopToFault() : stopToDisabled();
    }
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

    // 动作执行期间，仅停止或故障请求可以中断控制器。
    if (state_ == ControlState::FLIP_ACTIVE && flip_motion_running_ &&
        event != ControlEvent::DISABLE_REQUEST &&
        event != ControlEvent::EMERGENCY_STOP &&
        event != ControlEvent::HARDWARE_FAULT) {
        return makeOutput();
    }
    switch (event) {
        case ControlEvent::FRONT_FLIP_REQUEST:
        case ControlEvent::LEFT_FLIP_REQUEST:
        case ControlEvent::RIGHT_FLIP_REQUEST:
        case ControlEvent::BACK_FLIP_REQUEST:
            if (state_ == ControlState::FLIP_ACTIVE && !flip_motion_running_ &&
                poweredTransitionPermitted(input)) {
                auto output = makeOutput();
                switch (event) {
                    case ControlEvent::FRONT_FLIP_REQUEST: output.flip_motion = FlipMotion::FRONT; break;
                    case ControlEvent::LEFT_FLIP_REQUEST: output.flip_motion = FlipMotion::LEFT; break;
                    case ControlEvent::RIGHT_FLIP_REQUEST: output.flip_motion = FlipMotion::RIGHT; break;
                    case ControlEvent::BACK_FLIP_REQUEST: output.flip_motion = FlipMotion::BACK; break;
                    default: break;
                }
                flip_motion_running_ = true;
                output.flip_motion_running = true;
                return output;
            }
            return makeOutput();
        case ControlEvent::NONE:
            return makeOutput();

        case ControlEvent::HARDWARE_FAULT:
            return stopToFault();

        case ControlEvent::EMERGENCY_STOP:
        case ControlEvent::DISABLE_REQUEST:
            return stopToDisabled();

        case ControlEvent::STAND_REQUEST:
            // STAND 使用参考项目的电平命令语义，可从 IDLE、SIT 和 RUN 接受；切换已开始后，持续按住 Start 不会重复执行。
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
                return transitionTo(ControlState::FLIP_ACTIVE);
            }
            if (state_ == ControlState::FLIP_ACTIVE && !flip_motion_running_ &&
                poweredTransitionPermitted(input)) {
                return transitionTo(ControlState::RL_ACTIVE);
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
        auto output = transitionTo(sit ? ControlState::LYING_DOWN : ControlState::FLIP_ACTIVE);
        output.flip_motion_running = false;
        output.flip_motion_finished = true;
        return output;
    }
    if (state_ == ControlState::STANDING_UP && input.interpolation_finished) {
        return transitionTo(ControlState::STAND_HOLD);
    }
    if (state_ == ControlState::LYING_DOWN && input.interpolation_finished) {
        return transitionTo(ControlState::PRONE_ENABLED);
    }
    return makeOutput();
}

}  // 命名空间结束：quadruped_fsm

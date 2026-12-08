#include "quadruped_fsm/joystick_interpreter.h"

#include <algorithm>
#include <cmath>

namespace quadruped_fsm
{

JoystickInterpreter::JoystickInterpreter(const JoystickConfig& config) noexcept
    : config_(config)
{
    if (!std::isfinite(config_.deadzone)) {
        config_.deadzone = 0.10;
    }
    config_.deadzone = std::max(0.0, std::min(0.999, config_.deadzone));

    if (!std::isfinite(config_.vel_x_limit) || config_.vel_x_limit < 0.0) {
        config_.vel_x_limit = 0.0;
    }
    if (!std::isfinite(config_.vel_y_limit) || config_.vel_y_limit < 0.0) {
        config_.vel_y_limit = 0.0;
    }
    if (!std::isfinite(config_.ang_limit) || config_.ang_limit < 0.0) {
        config_.ang_limit = 0.0;
    }
    if (!std::isfinite(config_.vel_x_min) || !std::isfinite(config_.vel_x_max) ||
        config_.vel_x_min > 0.0 || config_.vel_x_max < 0.0 ||
        config_.vel_x_min > config_.vel_x_max) {
        config_.vel_x_min = -config_.vel_x_limit;
        config_.vel_x_max = config_.vel_x_limit;
    }
    if (!std::isfinite(config_.vel_y_min) || !std::isfinite(config_.vel_y_max) ||
        config_.vel_y_min > 0.0 || config_.vel_y_max < 0.0 ||
        config_.vel_y_min > config_.vel_y_max) {
        config_.vel_y_min = -config_.vel_y_limit;
        config_.vel_y_max = config_.vel_y_limit;
    }
    if (!std::isfinite(config_.ang_min) || !std::isfinite(config_.ang_max) ||
        config_.ang_min > 0.0 || config_.ang_max < 0.0 ||
        config_.ang_min > config_.ang_max) {
        config_.ang_min = -config_.ang_limit;
        config_.ang_max = config_.ang_limit;
    }
}

double JoystickInterpreter::finiteAxis(const double value) noexcept
{
    if (!std::isfinite(value)) {
        return 0.0;
    }
    return std::max(-1.0, std::min(1.0, value));
}

double JoystickInterpreter::applyDeadzone(const double value, const double deadzone) noexcept
{
    const double axis = finiteAxis(value);
    const double magnitude = std::abs(axis);
    if (magnitude <= deadzone) {
        return 0.0;
    }
    if (deadzone >= 1.0) {
        return 0.0;
    }

    const double scaled = (magnitude - deadzone) / (1.0 - deadzone);
    return std::copysign(std::min(1.0, scaled), axis);
}

ControlEvent JoystickInterpreter::update(const JoystickSnapshot& snapshot) noexcept
{
    // 参考项目中 Center 是电平停止命令。保持电平触发也可防止停止按钮持续按住时，下一帧又接受新的带电命令。
    if (!snapshot.start_pressed) suppress_start_ = false;
    if (!snapshot.rb_pressed) suppress_rb_ = false;
    if (!snapshot.lb_pressed) suppress_lb_ = false;
    const bool center_event = snapshot.center_pressed;
    const bool back_event = snapshot.back_pressed && !previous_.back_pressed;

    // 模式键均锁存到按键释放，防止一次长按跨越状态边界后触发另一种动作。
    const bool face_edge = !previous_.a_pressed && !previous_.b_pressed &&
                           !previous_.x_pressed && !previous_.y_pressed;
    previous_ = snapshot;

    if (center_event) {
        return ControlEvent::EMERGENCY_STOP;
    }
    if (back_event) {
        return ControlEvent::NORMAL_STOP_REQUEST;
    }

    // 起立与翻转动作使用 LT+RT 组合键；普通 LB/RB 分别请求左右打滚。
    if (snapshot.start_pressed && snapshot.lt_pressed && snapshot.rt_pressed &&
        !suppress_start_) {
        suppress_start_ = true;
        return ControlEvent::START_REQUEST;
    }
    if (snapshot.lb_pressed && !lb_latch_ && !suppress_lb_) {
        lb_latch_ = true;
        if (snapshot.lt_pressed && snapshot.rt_pressed) {
            return ControlEvent::HANDSTAND_TOGGLE;
        }
        return ControlEvent::LB_REQUEST;
    }
    if (snapshot.rb_pressed && !rb_latch_ && !suppress_rb_) {
        rb_latch_ = true;
        if (snapshot.lt_pressed && snapshot.rt_pressed) {
            return ControlEvent::INVERTED_TOGGLE;
        }
        return ControlEvent::RB_REQUEST;
    }
    if (!snapshot.lb_pressed) {
        lb_latch_ = false;
    }
    if (!snapshot.rb_pressed) {
        rb_latch_ = false;
    }
    if (!snapshot.lt_pressed || !snapshot.rt_pressed) {
        return ControlEvent::NONE;
    }
    const int faces = int(snapshot.a_pressed) + int(snapshot.b_pressed) +
                      int(snapshot.x_pressed) + int(snapshot.y_pressed);
    if (!snapshot.lb_pressed && face_edge && faces == 1) {
        if (snapshot.y_pressed) return ControlEvent::FRONT_FLIP_REQUEST;
        if (snapshot.x_pressed) return ControlEvent::LEFT_FLIP_REQUEST;
        if (snapshot.b_pressed) return ControlEvent::RIGHT_FLIP_REQUEST;
        if (snapshot.a_pressed) return ControlEvent::BACK_FLIP_REQUEST;
    }
    return ControlEvent::NONE;
}

VelocityCommand JoystickInterpreter::velocityCommand(const JoystickSnapshot& snapshot) const noexcept
{
    const double x = applyDeadzone(snapshot.left_y, config_.deadzone);
    const double y = applyDeadzone(snapshot.left_x, config_.deadzone);
    const double yaw = applyDeadzone(snapshot.right_x, config_.deadzone);

    VelocityCommand command{};
    const double x_axis = config_.invert_vel_x ? -x : x;
    const double y_axis = config_.invert_vel_y ? -y : y;
    const double yaw_axis = config_.invert_ang ? -yaw : yaw;
    if (config_.use_asymmetric_limits) {
        const auto scale = [](const double value, const double lower,
                              const double upper) {
            return value >= 0.0 ? value * upper : value * std::abs(lower);
        };
        command.vel_x = scale(x_axis, config_.vel_x_min, config_.vel_x_max);
        command.vel_y = scale(y_axis, config_.vel_y_min, config_.vel_y_max);
        command.ang = scale(yaw_axis, config_.ang_min, config_.ang_max);
    } else {
        command.vel_x = x_axis * config_.vel_x_limit;
        command.vel_y = y_axis * config_.vel_y_limit;
        command.ang = yaw_axis * config_.ang_limit;
    }
    return command;
}

void JoystickInterpreter::setVelocityLimits(const double vel_x_min, const double vel_x_max,
                                            const double vel_y_min, const double vel_y_max,
                                            const double ang_min, const double ang_max) noexcept
{
    config_.vel_x_min = vel_x_min;
    config_.vel_x_max = vel_x_max;
    config_.vel_y_min = vel_y_min;
    config_.vel_y_max = vel_y_max;
    config_.ang_min = ang_min;
    config_.ang_max = ang_max;
    config_.use_asymmetric_limits = true;
}

void JoystickInterpreter::synchronize(const JoystickSnapshot& snapshot) noexcept
{
    previous_ = snapshot;
    previous_.back_pressed = false;  // Back 与 Home 一样可立即使用。
    lb_latch_ = snapshot.lb_pressed;
    rb_latch_ = snapshot.rb_pressed;
    suppress_start_ = snapshot.start_pressed;
    suppress_rb_ = snapshot.rb_pressed;
    suppress_lb_ = snapshot.lb_pressed;
}

void JoystickInterpreter::reset() noexcept
{
    previous_ = JoystickSnapshot{};
    lb_latch_ = rb_latch_ = false;
    suppress_start_ = suppress_rb_ = suppress_lb_ = false;
}

}  // 命名空间结束：quadruped_fsm

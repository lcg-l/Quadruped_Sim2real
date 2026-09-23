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
    // Center is a level stop command in the reference project. Keeping it
    // level-triggered also prevents a held stop button from being followed by
    // a new powered command on the next frame.
    const bool center_event = snapshot.center_pressed;
    const bool back_event = snapshot.back_pressed && !previous_.back_pressed;

    // The reference controller uses both triggers as an arm switch.  Start
    // and RB are level commands; transitionTo() makes holding either one
    // harmless after the requested state has been reached.  LB is the only
    // mode button that needs a latch because it toggles RUN.
    previous_ = snapshot;

    if (center_event) {
        return ControlEvent::EMERGENCY_STOP;
    }
    if (back_event) {
        return ControlEvent::DISABLE_REQUEST;
    }

    if (!snapshot.lt_pressed || !snapshot.rt_pressed) {
        lb_latch_ = false;
        return ControlEvent::NONE;
    }
    if (snapshot.start_pressed) {
        return ControlEvent::STAND_REQUEST;
    }
    if (snapshot.rb_pressed) {
        return ControlEvent::SIT_REQUEST;
    }
    if (snapshot.lb_pressed && !lb_latch_) {
        lb_latch_ = true;
        return ControlEvent::TOGGLE_RUN_REQUEST;
    }
    if (!snapshot.lb_pressed) {
        lb_latch_ = false;
    }
    return ControlEvent::NONE;
}

VelocityCommand JoystickInterpreter::velocityCommand(const JoystickSnapshot& snapshot) const noexcept
{
    const double x = applyDeadzone(snapshot.left_y, config_.deadzone);
    const double y = applyDeadzone(snapshot.left_x, config_.deadzone);
    const double yaw = applyDeadzone(snapshot.right_x, config_.deadzone);

    VelocityCommand command{};
    command.vel_x = (config_.invert_vel_x ? -x : x) * config_.vel_x_limit;
    command.vel_y = (config_.invert_vel_y ? -y : y) * config_.vel_y_limit;
    command.ang = (config_.invert_ang ? -yaw : yaw) * config_.ang_limit;
    return command;
}

void JoystickInterpreter::reset() noexcept
{
    previous_ = JoystickSnapshot{};
    lb_latch_ = false;
}

}  // namespace quadruped_fsm

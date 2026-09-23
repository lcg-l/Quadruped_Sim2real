#ifndef QUADRUPED_FSM_JOYSTICK_INTERPRETER_H
#define QUADRUPED_FSM_JOYSTICK_INTERPRETER_H

#include "quadruped_fsm/fsm_types.h"

namespace quadruped_fsm
{

class JoystickInterpreter
{
public:
    explicit JoystickInterpreter(const JoystickConfig& config = JoystickConfig{}) noexcept;

    // Returns at most one event per input frame.  Start/RB follow the
    // reference project's level semantics; LB is latched until released or
    // until either arming trigger is released.
    ControlEvent update(const JoystickSnapshot& snapshot) noexcept;

    // Convert normalized axes to the configured command units.  Command
    // gating by RL_ACTIVE is intentionally left to the deployment coordinator.
    VelocityCommand velocityCommand(const JoystickSnapshot& snapshot) const noexcept;

    void reset() noexcept;

    const JoystickConfig& config() const noexcept { return config_; }

private:
    static double applyDeadzone(double value, double deadzone) noexcept;
    static double finiteAxis(double value) noexcept;

    JoystickConfig config_{};
    JoystickSnapshot previous_{};
    bool lb_latch_{false};
};

}  // namespace quadruped_fsm

#endif  // QUADRUPED_FSM_JOYSTICK_INTERPRETER_H

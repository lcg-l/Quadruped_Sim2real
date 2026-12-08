#ifndef QUADRUPED_FSM_JOYSTICK_INTERPRETER_H
#define QUADRUPED_FSM_JOYSTICK_INTERPRETER_H

#include "quadruped_fsm/fsm_types.h"

namespace quadruped_fsm
{

class JoystickInterpreter
{
public:
    explicit JoystickInterpreter(const JoystickConfig& config = JoystickConfig{}) noexcept;

    // 每个输入帧最多返回一个事件。模式键保持锁存，直到自身释放。
    ControlEvent update(const JoystickSnapshot& snapshot) noexcept;

    // 将归一化轴转换为配置的指令单位。是否允许 RL_ACTIVE 指令由部署协调器控制。
    VelocityCommand velocityCommand(const JoystickSnapshot& snapshot) const noexcept;
    void setVelocityLimits(double vel_x_min, double vel_x_max,
                           double vel_y_min, double vel_y_max,
                           double ang_min, double ang_max) noexcept;

    // 重连后初始化输入历史。按住的模式按钮必须松开再按；摇杆和扳机无需回中。重连首帧也可立即停止。
    void synchronize(const JoystickSnapshot& snapshot) noexcept;
    void reset() noexcept;

    const JoystickConfig& config() const noexcept { return config_; }

private:
    static double applyDeadzone(double value, double deadzone) noexcept;
    static double finiteAxis(double value) noexcept;

    JoystickConfig config_{};
    JoystickSnapshot previous_{};
    bool lb_latch_{false};
    bool rb_latch_{false};
    bool suppress_start_{false};
    bool suppress_rb_{false};
    bool suppress_lb_{false};
};

}  // 命名空间结束：quadruped_fsm

#endif  // 头文件保护结束：QUADRUPED_FSM_JOYSTICK_INTERPRETER_H。

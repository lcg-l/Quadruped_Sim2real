#include <gtest/gtest.h>

#include <limits>

#include "quadruped_fsm/joystick_interpreter.h"

namespace quadruped_fsm
{

TEST(JoystickInterpreterTest, ReferenceModeCommandsRequireBothTriggers)
{
    JoystickInterpreter interpreter;
    JoystickSnapshot snapshot{};

    snapshot.start_pressed = true;
    EXPECT_EQ(interpreter.update(snapshot), ControlEvent::NONE);

    snapshot.lt_pressed = true;
    snapshot.rt_pressed = true;
    EXPECT_EQ(interpreter.update(snapshot), ControlEvent::STAND_REQUEST);
    // Start is a level command in the reference project.
    EXPECT_EQ(interpreter.update(snapshot), ControlEvent::STAND_REQUEST);

    snapshot.start_pressed = false;
    snapshot.rb_pressed = true;
    EXPECT_EQ(interpreter.update(snapshot), ControlEvent::SIT_REQUEST);
    snapshot.rb_pressed = false;
    snapshot.lt_pressed = false;
    EXPECT_EQ(interpreter.update(snapshot), ControlEvent::NONE);
}

TEST(JoystickInterpreterTest, ReferenceLbToggleUsesArmAwareLatch)
{
    JoystickInterpreter interpreter;
    JoystickSnapshot snapshot{};
    snapshot.lt_pressed = true;
    snapshot.rt_pressed = true;
    snapshot.lb_pressed = true;

    EXPECT_EQ(interpreter.update(snapshot), ControlEvent::TOGGLE_RUN_REQUEST);
    EXPECT_EQ(interpreter.update(snapshot), ControlEvent::NONE);

    snapshot.lb_pressed = false;
    EXPECT_EQ(interpreter.update(snapshot), ControlEvent::NONE);
    snapshot.lb_pressed = true;
    EXPECT_EQ(interpreter.update(snapshot), ControlEvent::TOGGLE_RUN_REQUEST);

    // Releasing either trigger resets the reference latch. Holding LB while
    // re-arming therefore produces one fresh toggle.
    snapshot.lt_pressed = false;
    EXPECT_EQ(interpreter.update(snapshot), ControlEvent::NONE);
    snapshot.lt_pressed = true;
    EXPECT_EQ(interpreter.update(snapshot), ControlEvent::TOGGLE_RUN_REQUEST);
}

TEST(JoystickInterpreterTest, AAndBDoNotChangeReferenceMode)
{
    JoystickInterpreter interpreter;
    JoystickSnapshot snapshot{};
    snapshot.lt_pressed = true;
    snapshot.rt_pressed = true;
    snapshot.a_pressed = true;
    snapshot.b_pressed = true;
    EXPECT_EQ(interpreter.update(snapshot), ControlEvent::NONE);
}

TEST(JoystickInterpreterTest, SafetyAndModeButtonsHavePriority)
{
    JoystickInterpreter interpreter;
    JoystickSnapshot snapshot{};
    snapshot.center_pressed = true;
    snapshot.back_pressed = true;
    snapshot.a_pressed = true;
    snapshot.b_pressed = true;
    EXPECT_EQ(interpreter.update(snapshot), ControlEvent::EMERGENCY_STOP);

    snapshot = JoystickSnapshot{};
    EXPECT_EQ(interpreter.update(snapshot), ControlEvent::NONE);
    snapshot.back_pressed = true;
    EXPECT_EQ(interpreter.update(snapshot), ControlEvent::DISABLE_REQUEST);
    // Back remains held and must not emit another stop event.
    EXPECT_EQ(interpreter.update(snapshot), ControlEvent::NONE);
}

TEST(JoystickInterpreterTest, AxisMappingAppliesDeadzoneAndLimits)
{
    JoystickConfig config{};
    config.deadzone = 0.2;
    config.vel_x_limit = 2.0;
    config.vel_y_limit = 3.0;
    config.ang_limit = 4.0;
    JoystickInterpreter interpreter(config);

    JoystickSnapshot snapshot{};
    snapshot.left_y = 0.2;
    snapshot.left_x = 1.0;
    snapshot.right_x = -1.0;
    VelocityCommand command = interpreter.velocityCommand(snapshot);
    EXPECT_DOUBLE_EQ(command.vel_x, 0.0);
    EXPECT_DOUBLE_EQ(command.vel_y, 3.0);
    EXPECT_DOUBLE_EQ(command.ang, -4.0);
}

TEST(JoystickInterpreterTest, AxisInversionAndNonFiniteInputAreSafe)
{
    JoystickConfig config{};
    config.deadzone = 0.0;
    config.invert_vel_x = true;
    config.invert_vel_y = true;
    config.invert_ang = true;
    JoystickInterpreter interpreter(config);

    JoystickSnapshot snapshot{};
    snapshot.left_y = 2.0;
    snapshot.left_x = -0.5;
    snapshot.right_x = std::numeric_limits<double>::quiet_NaN();
    VelocityCommand command = interpreter.velocityCommand(snapshot);
    EXPECT_DOUBLE_EQ(command.vel_x, -1.0);
    EXPECT_DOUBLE_EQ(command.vel_y, 0.5);
    EXPECT_DOUBLE_EQ(command.ang, 0.0);
}

}  // namespace quadruped_fsm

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
    EXPECT_EQ(interpreter.update(snapshot), ControlEvent::START_REQUEST);
    // 长按不能跨越状态边界重放。
    EXPECT_EQ(interpreter.update(snapshot), ControlEvent::NONE);

    snapshot.start_pressed = false;
    snapshot.rb_pressed = true;
    EXPECT_EQ(interpreter.update(snapshot), ControlEvent::RB_REQUEST);
    EXPECT_EQ(interpreter.update(snapshot), ControlEvent::NONE);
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

    EXPECT_EQ(interpreter.update(snapshot), ControlEvent::LB_REQUEST);
    EXPECT_EQ(interpreter.update(snapshot), ControlEvent::NONE);

    snapshot.lb_pressed = false;
    EXPECT_EQ(interpreter.update(snapshot), ControlEvent::NONE);
    snapshot.lb_pressed = true;
    EXPECT_EQ(interpreter.update(snapshot), ControlEvent::LB_REQUEST);

    // 松开任一扳机会重置锁存，因此按住 LB 重新使能时会产生一次新的切换。
    snapshot.lt_pressed = false;
    EXPECT_EQ(interpreter.update(snapshot), ControlEvent::NONE);
    snapshot.lt_pressed = true;
    EXPECT_EQ(interpreter.update(snapshot), ControlEvent::LB_REQUEST);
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
    EXPECT_EQ(interpreter.update(snapshot), ControlEvent::NORMAL_STOP_REQUEST);
    // Back 仍处于按住状态，不应再次产生停止事件。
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

TEST(JoystickInterpreterTest, AsymmetricAxisLimitsShapeForwardAndReverseSeparately)
{
    JoystickConfig config{};
    config.deadzone = 0.0;
    config.use_asymmetric_limits = true;
    config.vel_x_min = -0.5;
    config.vel_x_max = 0.8;
    config.vel_y_min = -0.4;
    config.vel_y_max = 0.4;
    config.ang_min = -0.5;
    config.ang_max = 0.5;
    JoystickInterpreter interpreter(config);

    JoystickSnapshot snapshot{};
    snapshot.left_y = 1.0;
    snapshot.left_x = -1.0;
    snapshot.right_x = -1.0;
    const auto command = interpreter.velocityCommand(snapshot);
    EXPECT_DOUBLE_EQ(command.vel_x, 0.8);
    EXPECT_DOUBLE_EQ(command.vel_y, -0.4);
    EXPECT_DOUBLE_EQ(command.ang, -0.5);
}

}  // 命名空间结束：quadruped_fsm

namespace quadruped_fsm {
TEST(JoystickInterpreterTest, FourFlipChordsAreSinglePressAndUnambiguous) {
    const std::array<ControlEvent,4> expected{{ControlEvent::FRONT_FLIP_REQUEST,
        ControlEvent::LEFT_FLIP_REQUEST,ControlEvent::RIGHT_FLIP_REQUEST,ControlEvent::BACK_FLIP_REQUEST}};
    for (int i=0;i<4;++i) {
        JoystickInterpreter input;
        JoystickSnapshot s; s.lt_pressed = s.rt_pressed = true;
        bool* buttons[] = {&s.y_pressed,&s.x_pressed,&s.b_pressed,&s.a_pressed};
        *buttons[i] = true;
        EXPECT_EQ(input.update(s),expected[i]);
        EXPECT_EQ(input.update(s),ControlEvent::NONE);
        s.lt_pressed=false; EXPECT_EQ(input.update(s),ControlEvent::NONE);
        s.lt_pressed=true; EXPECT_EQ(input.update(s),ControlEvent::NONE);
        *buttons[i]=false; EXPECT_EQ(input.update(s),ControlEvent::NONE);
        *buttons[i]=true; EXPECT_EQ(input.update(s),expected[i]);
    }
    JoystickInterpreter input; JoystickSnapshot s;
    s.lt_pressed=s.rt_pressed=s.x_pressed=s.y_pressed=true;
    EXPECT_EQ(input.update(s),ControlEvent::NONE);
    s.x_pressed=false; EXPECT_EQ(input.update(s),ControlEvent::NONE);
    s.center_pressed=true; EXPECT_EQ(input.update(s),ControlEvent::EMERGENCY_STOP);
}
TEST(JoystickInterpreterTest, FaceHeldBeforeArmingDoesNotLaunch) {
    JoystickInterpreter input; JoystickSnapshot s; s.y_pressed=true;
    EXPECT_EQ(input.update(s),ControlEvent::NONE);
    s.lt_pressed=s.rt_pressed=true; EXPECT_EQ(input.update(s),ControlEvent::NONE);
}
}

namespace quadruped_fsm {
TEST(JoystickInterpreterTest, ReconnectDoesNotReplayHeldModesAndNeedsNoAxisNeutral) {
    JoystickInterpreter interpreter;
    JoystickSnapshot snapshot;
    snapshot.lt_pressed = snapshot.rt_pressed = true;
    snapshot.start_pressed = snapshot.rb_pressed = snapshot.lb_pressed = true;
    snapshot.left_x = 1.0; snapshot.right_x = -1.0;
    interpreter.synchronize(snapshot);
    for (int i = 0; i < 3; ++i) EXPECT_EQ(interpreter.update(snapshot), ControlEvent::NONE);
    snapshot.lt_pressed = false;
    EXPECT_EQ(interpreter.update(snapshot), ControlEvent::NONE);
    snapshot.lt_pressed = true;
    EXPECT_EQ(interpreter.update(snapshot), ControlEvent::NONE);
    snapshot.start_pressed = false;
    EXPECT_EQ(interpreter.update(snapshot), ControlEvent::NONE);
    snapshot.start_pressed = true;
    EXPECT_EQ(interpreter.update(snapshot), ControlEvent::START_REQUEST);
}
TEST(JoystickInterpreterTest, ReconnectHeldFlipRequiresANewPress) {
    JoystickInterpreter interpreter;
    JoystickSnapshot snapshot;
    snapshot.lt_pressed = snapshot.rt_pressed = snapshot.x_pressed = true;
    interpreter.synchronize(snapshot);
    EXPECT_EQ(interpreter.update(snapshot), ControlEvent::NONE);
    snapshot.x_pressed = false;
    interpreter.update(snapshot);
    snapshot.x_pressed = true;
    EXPECT_EQ(interpreter.update(snapshot), ControlEvent::LEFT_FLIP_REQUEST);
}
TEST(JoystickInterpreterTest, HomeAndBackWorkOnFirstReconnectFrameWithoutTriggers) {
    for (bool home : {false, true}) {
        JoystickInterpreter interpreter;
        JoystickSnapshot snapshot;
        snapshot.center_pressed = home;
        snapshot.back_pressed = !home;
        interpreter.synchronize(snapshot);
        EXPECT_EQ(interpreter.update(snapshot), home ? ControlEvent::EMERGENCY_STOP : ControlEvent::NORMAL_STOP_REQUEST);
    }
}
}

#include <gtest/gtest.h>

#include <array>
#include <utility>

#include "quadruped_fsm/control_state_machine.h"

namespace quadruped_fsm
{
namespace
{

FsmInput healthy()
{
    FsmInput input{};
    input.run_permitted = true;
    input.controlled_stop_permitted = true;
    return input;
}

void enterRun(ControlStateMachine& fsm)
{
    ASSERT_EQ(fsm.handle(ControlEvent::START_REQUEST, healthy()).state,
              ControlState::STANDING_UP);
    FsmInput input = healthy();
    input.interpolation_finished = true;
    ASSERT_EQ(fsm.update(input).state, ControlState::RL_ACTIVE);
}

}  // namespace

TEST(ControlStateMachineTest, StartsDisabledAndProne)
{
    ControlStateMachine fsm;
    const auto output = fsm.update();
    EXPECT_EQ(output.state, ControlState::PRONE_DISABLED);
    EXPECT_TRUE(output.zero_velocity);
    EXPECT_FALSE(output.accept_policy_action);
}

TEST(ControlStateMachineTest, StandCompletionEntersRunDirectly)
{
    ControlStateMachine fsm;
    auto output = fsm.handle(ControlEvent::START_REQUEST, healthy());
    ASSERT_EQ(output.state, ControlState::STANDING_UP);
    EXPECT_TRUE(output.start_pose_interpolation);
    EXPECT_EQ(output.pose_target, PoseTarget::STAND);

    FsmInput input = healthy();
    input.interpolation_finished = true;
    output = fsm.update(input);
    EXPECT_EQ(output.state, ControlState::RL_ACTIVE);
    EXPECT_TRUE(output.accept_policy_action);
    EXPECT_TRUE(output.reset_policy_context);
}

TEST(ControlStateMachineTest, StandRequiresRunAndHardwareReadiness)
{
    for (int failure = 0; failure < 5; ++failure) {
        StateMachineConfig config{};
        config.require_healthy_imu_for_enable = true;
        config.require_fresh_joystick_for_enable = true;
        ControlStateMachine fsm(config);
        FsmInput input = healthy();
        if (failure == 0) input.motor_feedback_healthy = false;
        if (failure == 1) input.imu_healthy = false;
        if (failure == 2) input.actuation_permitted = false;
        if (failure == 3) input.joystick_fresh = false;
        if (failure == 4) input.run_permitted = false;
        EXPECT_EQ(fsm.handle(ControlEvent::START_REQUEST, input).state,
                  ControlState::PRONE_DISABLED);
    }
}

TEST(ControlStateMachineTest, RunReadinessLossDuringStandReturnsToIdleSafely)
{
    ControlStateMachine fsm;
    ASSERT_EQ(fsm.handle(ControlEvent::START_REQUEST, healthy()).state,
              ControlState::STANDING_UP);
    FsmInput input = healthy();
    input.run_permitted = false;
    auto output = fsm.update(input);
    ASSERT_EQ(output.state, ControlState::LYING_DOWN);
    EXPECT_TRUE(output.start_pose_interpolation);
    input.interpolation_finished = true;
    output = fsm.update(input);
    EXPECT_EQ(output.state, ControlState::PRONE_DISABLED);
    EXPECT_TRUE(output.request_stop);
}

TEST(ControlStateMachineTest, RunReadinessLossDuringRunSitsAndStops)
{
    ControlStateMachine fsm;
    enterRun(fsm);
    FsmInput input = healthy();
    input.run_permitted = false;
    auto output = fsm.update(input);
    ASSERT_EQ(output.state, ControlState::LYING_DOWN);
    input.interpolation_finished = true;
    output = fsm.update(input);
    EXPECT_EQ(output.state, ControlState::PRONE_DISABLED);
    EXPECT_TRUE(output.request_stop);
}

TEST(ControlStateMachineTest, RunReadinessLossDuringFlipSitsAfterLanding)
{
    ControlStateMachine fsm;
    enterRun(fsm);
    fsm.handle(ControlEvent::FRONT_FLIP_REQUEST, healthy());
    FsmInput input = healthy();
    input.run_permitted = false;
    EXPECT_EQ(fsm.update(input).state, ControlState::FLIP_ACTIVE);
    input.flip_finished = true;
    const auto output = fsm.update(input);
    EXPECT_EQ(output.state, ControlState::LYING_DOWN);
    EXPECT_TRUE(output.start_pose_interpolation);
}

TEST(ControlStateMachineTest, CustomActionStubsKeepRunAndGeneration)
{
    for (const auto event : {ControlEvent::LB_REQUEST, ControlEvent::RB_REQUEST,
                             ControlEvent::START_REQUEST}) {
        ControlStateMachine fsm;
        enterRun(fsm);
        const auto generation = fsm.generation();
        const auto output = fsm.handle(event, healthy());
        EXPECT_EQ(output.state, ControlState::RL_ACTIVE);
        EXPECT_EQ(output.generation, generation);
        EXPECT_FALSE(output.state_changed);
        EXPECT_TRUE(output.accept_policy_action);
        EXPECT_FALSE(output.reset_policy_context);
    }
}

TEST(ControlStateMachineTest, FaceButtonsStartSingleLayerFlipFromRun)
{
    const std::array<std::pair<ControlEvent, FlipMotion>, 4> requests{{
        {ControlEvent::FRONT_FLIP_REQUEST, FlipMotion::FRONT},
        {ControlEvent::LEFT_FLIP_REQUEST, FlipMotion::LEFT},
        {ControlEvent::RIGHT_FLIP_REQUEST, FlipMotion::RIGHT},
        {ControlEvent::BACK_FLIP_REQUEST, FlipMotion::BACK},
    }};
    for (const auto& request : requests) {
        ControlStateMachine fsm;
        enterRun(fsm);
        const auto output = fsm.handle(request.first, healthy());
        EXPECT_EQ(output.state, ControlState::FLIP_ACTIVE);
        EXPECT_EQ(output.flip_motion, request.second);
        EXPECT_TRUE(output.flip_motion_running);
        EXPECT_FALSE(output.accept_policy_action);
    }
}

TEST(ControlStateMachineTest, FlipCompletionReturnsToRun)
{
    ControlStateMachine fsm;
    enterRun(fsm);
    fsm.handle(ControlEvent::BACK_FLIP_REQUEST, healthy());
    FsmInput input = healthy();
    input.flip_finished = true;
    const auto output = fsm.update(input);
    EXPECT_EQ(output.state, ControlState::RL_ACTIVE);
    EXPECT_TRUE(output.flip_motion_finished);
    EXPECT_FALSE(output.flip_motion_running);
    EXPECT_TRUE(output.accept_policy_action);
}

TEST(ControlStateMachineTest, BackSitsThenStopsToIdle)
{
    ControlStateMachine fsm;
    enterRun(fsm);
    auto output = fsm.handle(ControlEvent::NORMAL_STOP_REQUEST, healthy());
    ASSERT_EQ(output.state, ControlState::LYING_DOWN);
    EXPECT_TRUE(output.start_pose_interpolation);
    EXPECT_FALSE(output.request_stop);

    FsmInput input = healthy();
    input.interpolation_finished = true;
    output = fsm.update(input);
    EXPECT_EQ(output.state, ControlState::PRONE_DISABLED);
    EXPECT_TRUE(output.request_stop);
}

TEST(ControlStateMachineTest, BackDuringFlipSitsAfterLanding)
{
    ControlStateMachine fsm;
    enterRun(fsm);
    fsm.handle(ControlEvent::LEFT_FLIP_REQUEST, healthy());
    EXPECT_EQ(fsm.handle(ControlEvent::NORMAL_STOP_REQUEST, healthy()).state,
              ControlState::FLIP_ACTIVE);
    FsmInput input = healthy();
    input.flip_finished = true;
    const auto output = fsm.update(input);
    EXPECT_EQ(output.state, ControlState::LYING_DOWN);
    EXPECT_TRUE(output.start_pose_interpolation);
}

TEST(ControlStateMachineTest, HomeUsesControlledFaultSitWhenPermitted)
{
    ControlStateMachine fsm;
    enterRun(fsm);
    auto output = fsm.handle(ControlEvent::EMERGENCY_STOP, healthy());
    ASSERT_EQ(output.state, ControlState::FAULT_SITTING);
    EXPECT_TRUE(output.start_pose_interpolation);
    EXPECT_FALSE(output.request_stop);
    EXPECT_FALSE(output.accept_policy_action);

    EXPECT_EQ(fsm.handle(ControlEvent::START_REQUEST, healthy()).state,
              ControlState::FAULT_SITTING);
    FsmInput input = healthy();
    input.interpolation_finished = true;
    output = fsm.update(input);
    EXPECT_EQ(output.state, ControlState::FAULT_STOP);
    EXPECT_TRUE(output.request_stop);
}

TEST(ControlStateMachineTest, HomeStopsImmediatelyWithoutControlledStopConditions)
{
    ControlStateMachine fsm;
    enterRun(fsm);
    FsmInput input = healthy();
    input.controlled_stop_permitted = false;
    const auto output = fsm.handle(ControlEvent::EMERGENCY_STOP, input);
    EXPECT_EQ(output.state, ControlState::FAULT_STOP);
    EXPECT_TRUE(output.request_stop);
}

TEST(ControlStateMachineTest, HardwareFaultAlwaysStopsImmediatelyAndLatches)
{
    ControlStateMachine fsm;
    enterRun(fsm);
    const auto output = fsm.handle(ControlEvent::HARDWARE_FAULT, healthy());
    EXPECT_EQ(output.state, ControlState::FAULT_STOP);
    EXPECT_TRUE(output.request_stop);
    EXPECT_EQ(fsm.handle(ControlEvent::START_REQUEST, healthy()).state,
              ControlState::FAULT_STOP);
}

TEST(ControlStateMachineTest, HealthLossDuringControlledFaultSitStopsImmediately)
{
    ControlStateMachine fsm;
    enterRun(fsm);
    ASSERT_EQ(fsm.handle(ControlEvent::EMERGENCY_STOP, healthy()).state,
              ControlState::FAULT_SITTING);
    FsmInput input = healthy();
    input.motor_feedback_healthy = false;
    const auto output = fsm.update(input);
    EXPECT_EQ(output.state, ControlState::FAULT_STOP);
    EXPECT_TRUE(output.request_stop);
}

TEST(ControlStateMachineTest, JoystickLossSitsAndStops)
{
    StateMachineConfig config{};
    config.require_fresh_joystick_for_enable = true;
    config.sit_on_joystick_loss = true;
    ControlStateMachine fsm(config);
    enterRun(fsm);
    FsmInput input = healthy();
    input.joystick_fresh = false;
    EXPECT_EQ(fsm.update(input).state, ControlState::LYING_DOWN);
    input.interpolation_finished = true;
    const auto output = fsm.update(input);
    EXPECT_EQ(output.state, ControlState::PRONE_DISABLED);
    EXPECT_TRUE(output.request_stop);
}

}  // namespace quadruped_fsm

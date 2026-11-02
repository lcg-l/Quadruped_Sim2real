#include <gtest/gtest.h>

#include <quadruped_fsm/control_state_machine.h>
#include <quadruped_fsm/joystick_interpreter.h>
#include <quadruped_fsm/pose_interpolator.h>
#include <quadruped_policy/observation_builder.h>
#include <quadruped_policy/observation_history.h>
#include <quadruped_policy/policy_types.h>
#include <quadruped_policy/policy_profile.h>

#include "mock_robot_backend.h"

namespace
{

using quadruped_fsm::ControlEvent;
using quadruped_fsm::ControlState;
using quadruped_fsm::FsmInput;
using quadruped_fsm::FsmOutput;

FsmInput healthy()
{
    return FsmInput{true, true, false};
}

FsmOutput applyStopResult(quadruped_fsm::ControlStateMachine& machine,
                          quadruped_deploy_test::MockRobotBackend& backend,
                          FsmOutput output)
{
    if (output.request_stop && !backend.stopAndFlush()) {
        output = machine.handle(ControlEvent::HARDWARE_FAULT, healthy());
    }
    return output;
}

TEST(DeployFsmIntegrationTest, OperatorSequenceMatchesRealRobotFlow)
{
    quadruped_deploy_test::MockRobotBackend backend;
    quadruped_fsm::ControlStateMachine machine;

    FsmOutput output = machine.handle(ControlEvent::START_REQUEST, healthy());
    ASSERT_EQ(output.state, ControlState::STANDING_UP);
    EXPECT_TRUE(output.start_pose_interpolation);

    output = machine.update(FsmInput{true, true, true});
    ASSERT_EQ(output.state, ControlState::RL_ACTIVE);
    EXPECT_TRUE(output.accept_policy_action);
    EXPECT_TRUE(output.reset_policy_context);

    const auto run_generation = output.generation;
    output = machine.handle(ControlEvent::LB_REQUEST, healthy());
    EXPECT_EQ(output.state, ControlState::RL_ACTIVE);
    EXPECT_EQ(output.generation, run_generation);

    output = machine.handle(ControlEvent::BACK_FLIP_REQUEST, healthy());
    ASSERT_EQ(output.state, ControlState::FLIP_ACTIVE);
    EXPECT_FALSE(output.accept_policy_action);
    EXPECT_EQ(output.flip_motion, quadruped_fsm::FlipMotion::BACK);
    FsmInput flip_done = healthy();
    flip_done.flip_finished = true;
    output = machine.update(flip_done);
    ASSERT_EQ(output.state, ControlState::RL_ACTIVE);

    output = machine.handle(ControlEvent::NORMAL_STOP_REQUEST, healthy());
    ASSERT_EQ(output.state, ControlState::LYING_DOWN);
    output = machine.update(FsmInput{true, true, true});
    EXPECT_EQ(output.state, ControlState::PRONE_DISABLED);
    EXPECT_TRUE(output.request_stop);
    EXPECT_TRUE(backend.stopAndFlush());
    EXPECT_EQ(backend.stop_calls, 1U);
}

TEST(DeployFsmIntegrationTest, ReferenceJoystickButtonsDriveReferenceTransitions)
{
    quadruped_fsm::JoystickInterpreter interpreter;
    quadruped_fsm::ControlStateMachine machine;
    const FsmInput input = healthy();
    quadruped_fsm::JoystickSnapshot snapshot{};
    snapshot.lt_pressed = true;
    snapshot.rt_pressed = true;

    snapshot.start_pressed = true;
    FsmOutput output = machine.handle(interpreter.update(snapshot), input);
    ASSERT_EQ(output.state, ControlState::STANDING_UP);
    EXPECT_TRUE(output.start_pose_interpolation);

    snapshot.start_pressed = false;
    EXPECT_EQ(interpreter.update(snapshot), ControlEvent::NONE);
    output = machine.update(FsmInput{true, true, true});
    ASSERT_EQ(output.state, ControlState::RL_ACTIVE);
    EXPECT_TRUE(output.accept_policy_action);

    snapshot.a_pressed = true;
    output = machine.handle(interpreter.update(snapshot), input);
    ASSERT_EQ(output.state, ControlState::FLIP_ACTIVE);
    EXPECT_EQ(output.flip_motion, quadruped_fsm::FlipMotion::BACK);
}

TEST(DeployFsmIntegrationTest, BackInvalidatesGenerationFromRl)
{
    quadruped_fsm::ControlStateMachine machine;
    machine.handle(ControlEvent::START_REQUEST, healthy());
    FsmOutput output = machine.update(FsmInput{true, true, true});
    const std::uint64_t rl_generation = output.generation;

    output = machine.handle(ControlEvent::NORMAL_STOP_REQUEST, healthy());
    EXPECT_EQ(output.state, ControlState::LYING_DOWN);
    EXPECT_GT(output.generation, rl_generation);
    EXPECT_TRUE(output.reset_policy_context);
    EXPECT_FALSE(output.request_stop);

    output = machine.update(FsmInput{true, true, true});
    EXPECT_EQ(output.state, ControlState::PRONE_DISABLED);
    EXPECT_TRUE(output.request_stop);
}

TEST(DeployFsmIntegrationTest, BackStopFailureLatchesFaultStop)
{
    quadruped_deploy_test::MockRobotBackend backend;
    backend.stop_ok = false;
    quadruped_fsm::ControlStateMachine machine;
    ASSERT_EQ(machine.handle(ControlEvent::START_REQUEST, healthy()).state,
              ControlState::STANDING_UP);

    FsmOutput output = machine.handle(ControlEvent::NORMAL_STOP_REQUEST, healthy());
    ASSERT_EQ(output.state, ControlState::LYING_DOWN);
    output = machine.update(FsmInput{true, true, true});
    ASSERT_EQ(output.state, ControlState::PRONE_DISABLED);
    output = applyStopResult(machine, backend, output);
    EXPECT_EQ(output.state, ControlState::FAULT_STOP);
    EXPECT_TRUE(output.request_stop);
    EXPECT_EQ(backend.stop_calls, 1U);
    EXPECT_EQ(machine.handle(ControlEvent::START_REQUEST, healthy()).state,
              ControlState::FAULT_STOP);
}

TEST(DeployFsmIntegrationTest, HomeControlledSitEndsInLatchedFaultStop)
{
    quadruped_fsm::ControlStateMachine machine;
    ASSERT_EQ(machine.handle(ControlEvent::START_REQUEST, healthy()).state,
              ControlState::STANDING_UP);

    FsmOutput output = machine.handle(ControlEvent::EMERGENCY_STOP, healthy());
    ASSERT_EQ(output.state, ControlState::FAULT_SITTING);
    EXPECT_FALSE(output.request_stop);
    output = machine.update(FsmInput{true, true, true});
    EXPECT_EQ(output.state, ControlState::FAULT_STOP);
    EXPECT_TRUE(output.request_stop);
    EXPECT_EQ(machine.handle(ControlEvent::START_REQUEST, healthy()).state,
              ControlState::FAULT_STOP);
}

TEST(DeployFsmIntegrationTest, HomeStopsImmediatelyWhenControlledSitIsUnsafe)
{
    quadruped_fsm::ControlStateMachine machine;
    FsmInput input = healthy();
    machine.handle(ControlEvent::START_REQUEST, input);
    input.controlled_stop_permitted = false;
    const auto output = machine.handle(ControlEvent::EMERGENCY_STOP, input);
    EXPECT_EQ(output.state, ControlState::FAULT_STOP);
    EXPECT_TRUE(output.request_stop);
    EXPECT_EQ(machine.handle(ControlEvent::START_REQUEST, input).state, ControlState::FAULT_STOP);
}

TEST(DeployFsmIntegrationTest, PolicyHistoryAndActionScaleRemainContractCompatible)
{
    quadruped_policy::ObservationBuilder builder;
    quadruped_policy::ObservationInput source{};
    source.projected_gravity = {0.0F, 0.0F, -1.0F};
    source.command = {0.3F, 0.0F, 0.0F};
    source.joint_position = quadruped_policy::kDefaultJointPosition;
    quadruped_policy::ObservationFrame frame = builder.build(source);

    quadruped_policy::ObservationHistory history;
    history.reset(frame);
    const quadruped_policy::PolicyInput input = history.currentFirst();
    EXPECT_EQ(input.size(), quadruped_policy::kPolicyInputSize);
    for (std::size_t frame_index = 0U;
         frame_index < quadruped_policy::kHistoryLength; ++frame_index) {
        EXPECT_EQ(input[frame_index * quadruped_policy::kSingleObservationSize + 3U],
                  0.0F);
        EXPECT_EQ(input[frame_index * quadruped_policy::kSingleObservationSize + 5U],
                  -1.0F);
    }

    quadruped_policy::Action action{};
    action.fill(1.0F);
    quadruped_policy::PolicyProfile profile;
    std::string error;
    ASSERT_TRUE(quadruped_policy::PolicyProfile::load(
        QUADRUPED_DEPLOY_SOURCE_DIR "/../../robot/ri_4530/policy/locomotion/config.yaml", "himloco", profile, &error)) << error;
    const auto target = quadruped_policy::actionToJointPosition(
        action, profile.default_joint_position, profile.action_scale);
    EXPECT_FLOAT_EQ(target[0], 0.25F);
    EXPECT_FLOAT_EQ(target[1], 1.4F);
    EXPECT_FLOAT_EQ(target[2], -1.3F);
}

}  // 命名空间结束。

#include <gtest/gtest.h>

#include <quadruped_fsm/control_state_machine.h>
#include <quadruped_fsm/joystick_interpreter.h>
#include <quadruped_fsm/pose_interpolator.h>
#include <quadruped_policy/observation_builder.h>
#include <quadruped_policy/observation_history.h>
#include <quadruped_policy/policy_types.h>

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

    FsmOutput output = machine.handle(ControlEvent::ENABLE_REQUEST, healthy());
    ASSERT_EQ(output.state, ControlState::PRONE_ENABLED);
    EXPECT_TRUE(output.request_hardware_enable);
    EXPECT_TRUE(output.capture_current_pose);
    EXPECT_FALSE(output.accept_policy_action);

    output = machine.handle(ControlEvent::TOGGLE_STAND_REQUEST, healthy());
    ASSERT_EQ(output.state, ControlState::STANDING_UP);
    EXPECT_TRUE(output.start_pose_interpolation);

    output = machine.update(FsmInput{true, true, true});
    ASSERT_EQ(output.state, ControlState::STAND_HOLD);
    EXPECT_FALSE(output.accept_policy_action);

    output = machine.handle(ControlEvent::TOGGLE_RL_REQUEST, healthy());
    ASSERT_EQ(output.state, ControlState::RL_ACTIVE);
    EXPECT_TRUE(output.accept_policy_action);
    EXPECT_TRUE(output.reset_policy_context);

    output = machine.handle(ControlEvent::TOGGLE_RL_REQUEST, healthy());
    ASSERT_EQ(output.state, ControlState::STAND_HOLD);
    EXPECT_FALSE(output.accept_policy_action);

    output = machine.handle(ControlEvent::TOGGLE_STAND_REQUEST, healthy());
    ASSERT_EQ(output.state, ControlState::LYING_DOWN);
    output = machine.update(FsmInput{true, true, true});
    ASSERT_EQ(output.state, ControlState::PRONE_ENABLED);

    output = machine.handle(ControlEvent::DISABLE_REQUEST, healthy());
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
    ASSERT_EQ(output.state, ControlState::STAND_HOLD);

    snapshot.lb_pressed = true;
    output = machine.handle(interpreter.update(snapshot), input);
    ASSERT_EQ(output.state, ControlState::RL_ACTIVE);
    EXPECT_TRUE(output.accept_policy_action);

    EXPECT_EQ(interpreter.update(snapshot), ControlEvent::NONE);
    snapshot.lb_pressed = false;
    EXPECT_EQ(interpreter.update(snapshot), ControlEvent::NONE);
    snapshot.lb_pressed = true;
    output = machine.handle(interpreter.update(snapshot), input);
    ASSERT_EQ(output.state, ControlState::STANDING_UP);
    EXPECT_TRUE(output.start_pose_interpolation);

    snapshot.lb_pressed = false;
    snapshot.rb_pressed = true;
    output = machine.handle(interpreter.update(snapshot), input);
    ASSERT_EQ(output.state, ControlState::LYING_DOWN);
    EXPECT_EQ(output.pose_target, quadruped_fsm::PoseTarget::PRONE);
}

TEST(DeployFsmIntegrationTest, BackInvalidatesGenerationFromRl)
{
    quadruped_fsm::ControlStateMachine machine;
    machine.handle(ControlEvent::ENABLE_REQUEST, healthy());
    machine.handle(ControlEvent::TOGGLE_STAND_REQUEST, healthy());
    machine.update(FsmInput{true, true, true});

    const std::uint64_t stand_generation = machine.generation();
    FsmOutput output = machine.handle(ControlEvent::TOGGLE_RL_REQUEST, healthy());
    ASSERT_EQ(output.state, ControlState::RL_ACTIVE);
    const std::uint64_t rl_generation = output.generation;
    EXPECT_GT(rl_generation, stand_generation);

    output = machine.handle(ControlEvent::DISABLE_REQUEST, healthy());
    EXPECT_EQ(output.state, ControlState::PRONE_DISABLED);
    EXPECT_GT(output.generation, rl_generation);
    EXPECT_TRUE(output.reset_policy_context);
    EXPECT_TRUE(output.request_hardware_stop);
}

TEST(DeployFsmIntegrationTest, DisableStopFailureLatchesFaultStop)
{
    quadruped_deploy_test::MockRobotBackend backend;
    backend.stop_ok = false;
    quadruped_fsm::ControlStateMachine machine;
    ASSERT_EQ(machine.handle(ControlEvent::ENABLE_REQUEST, healthy()).state,
              ControlState::PRONE_ENABLED);

    FsmOutput output = machine.handle(ControlEvent::DISABLE_REQUEST, healthy());
    ASSERT_EQ(output.state, ControlState::PRONE_DISABLED);
    output = applyStopResult(machine, backend, output);
    EXPECT_EQ(output.state, ControlState::FAULT_STOP);
    EXPECT_TRUE(output.request_stop);
    EXPECT_EQ(backend.stop_calls, 1U);
    EXPECT_EQ(machine.handle(ControlEvent::ENABLE_REQUEST, healthy()).state,
              ControlState::FAULT_STOP);
}

TEST(DeployFsmIntegrationTest, EmergencyStopFailureLatchesFaultStop)
{
    quadruped_deploy_test::MockRobotBackend backend;
    backend.stop_ok = false;
    quadruped_fsm::ControlStateMachine machine;
    ASSERT_EQ(machine.handle(ControlEvent::ENABLE_REQUEST, healthy()).state,
              ControlState::PRONE_ENABLED);

    FsmOutput output = machine.handle(ControlEvent::EMERGENCY_STOP, healthy());
    ASSERT_EQ(output.state, ControlState::PRONE_DISABLED);
    output = applyStopResult(machine, backend, output);
    EXPECT_EQ(output.state, ControlState::FAULT_STOP);
    EXPECT_TRUE(output.request_stop);
    EXPECT_EQ(machine.handle(ControlEvent::ENABLE_REQUEST, healthy()).state,
              ControlState::FAULT_STOP);
}

TEST(DeployFsmIntegrationTest, JoystickTimeoutStopFailureCannotNeutralRearm)
{
    quadruped_deploy_test::MockRobotBackend backend;
    backend.stop_ok = false;
    quadruped_fsm::StateMachineConfig config{};
    config.require_fresh_joystick_for_enable = true;
    config.stop_on_joystick_loss = true;
    quadruped_fsm::ControlStateMachine machine(config);
    FsmInput input = healthy();
    input.joystick_fresh = true;
    input.joystick_neutral = true;
    machine.handle(ControlEvent::NONE, input);
    ASSERT_EQ(machine.handle(ControlEvent::ENABLE_REQUEST, input).state,
              ControlState::PRONE_ENABLED);

    input.joystick_fresh = false;
    input.joystick_neutral = false;
    FsmOutput output = machine.update(input);
    ASSERT_EQ(output.state, ControlState::PRONE_DISABLED);
    ASSERT_TRUE(output.joystick_rearm_required);
    output = applyStopResult(machine, backend, output);
    ASSERT_EQ(output.state, ControlState::FAULT_STOP);

    input.joystick_fresh = true;
    input.joystick_neutral = true;
    EXPECT_EQ(machine.update(input).state, ControlState::FAULT_STOP);
    EXPECT_EQ(machine.handle(ControlEvent::ENABLE_REQUEST, input).state,
              ControlState::FAULT_STOP);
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
    const auto target = quadruped_policy::actionToJointPosition(action);
    EXPECT_FLOAT_EQ(target[0], 0.125F);
    EXPECT_FLOAT_EQ(target[1], 1.4F);
    EXPECT_FLOAT_EQ(target[2], -1.3F);
}

}  // namespace

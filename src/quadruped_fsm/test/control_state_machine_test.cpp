#include <gtest/gtest.h>

#include "quadruped_fsm/control_state_machine.h"

namespace quadruped_fsm
{

namespace
{

FsmInput healthyInput()
{
    return FsmInput{};
}

void enableAndStand(ControlStateMachine& fsm)
{
    FsmOutput output = fsm.handle(ControlEvent::ENABLE_REQUEST, healthyInput());
    ASSERT_EQ(output.state, ControlState::PRONE_ENABLED);
    EXPECT_TRUE(output.request_hardware_enable);
    EXPECT_TRUE(output.capture_current_pose);

    output = fsm.handle(ControlEvent::TOGGLE_STAND_REQUEST, healthyInput());
    ASSERT_EQ(output.state, ControlState::STANDING_UP);
    EXPECT_TRUE(output.start_pose_interpolation);
    EXPECT_EQ(output.pose_target, PoseTarget::STAND);

    output = fsm.update(FsmInput{true, true, true});
    EXPECT_EQ(output.state, ControlState::STAND_HOLD);
    EXPECT_TRUE(output.state_changed);
}

}  // namespace

TEST(ControlStateMachineTest, InitialStateIsProneAndDisabled)
{
    ControlStateMachine fsm;
    const FsmOutput output = fsm.update();
    EXPECT_EQ(output.state, ControlState::PRONE_DISABLED);
    EXPECT_FALSE(output.accept_policy_action);
    EXPECT_TRUE(output.zero_velocity);
    EXPECT_FALSE(output.request_stop);
}

TEST(ControlStateMachineTest, EnableOnlyCapturesAndHoldsCurrentPose)
{
    ControlStateMachine fsm;
    const std::uint64_t initial_generation = fsm.generation();
    const FsmOutput output = fsm.handle(ControlEvent::ENABLE_REQUEST);
    EXPECT_EQ(output.state, ControlState::PRONE_ENABLED);
    EXPECT_TRUE(output.request_hardware_enable);
    EXPECT_TRUE(output.capture_current_pose);
    EXPECT_FALSE(output.start_pose_interpolation);
    EXPECT_GT(output.generation, initial_generation);
    EXPECT_FALSE(output.accept_policy_action);
}

TEST(ControlStateMachineTest, EnableRequiresHealthyMotorFeedback)
{
    ControlStateMachine fsm;
    FsmInput input{};
    input.motor_feedback_healthy = false;
    const FsmOutput output = fsm.handle(ControlEvent::ENABLE_REQUEST, input);
    EXPECT_EQ(output.state, ControlState::PRONE_DISABLED);
    EXPECT_FALSE(output.request_hardware_enable);
}

TEST(ControlStateMachineTest, JoystickLossStopsAndRequiresNeutralRearm)
{
    StateMachineConfig config{};
    config.require_fresh_joystick_for_enable = true;
    config.stop_on_joystick_loss = true;
    ControlStateMachine fsm(config);

    FsmInput input{};
    ASSERT_EQ(fsm.handle(ControlEvent::ENABLE_REQUEST, input).state,
              ControlState::PRONE_ENABLED);
    input.joystick_fresh = false;
    input.joystick_neutral = false;
    FsmOutput output = fsm.update(input);
    EXPECT_EQ(output.state, ControlState::PRONE_DISABLED);
    EXPECT_TRUE(output.request_stop);
    EXPECT_TRUE(output.joystick_rearm_required);

    input.joystick_fresh = true;
    output = fsm.handle(ControlEvent::ENABLE_REQUEST, input);
    EXPECT_EQ(output.state, ControlState::PRONE_DISABLED);
    EXPECT_FALSE(output.request_hardware_enable);
    EXPECT_TRUE(output.joystick_rearm_required);

    input.joystick_neutral = true;
    output = fsm.handle(ControlEvent::NONE, input);
    EXPECT_FALSE(output.joystick_rearm_required);
    input.joystick_neutral = false;
    output = fsm.handle(ControlEvent::ENABLE_REQUEST, input);
    EXPECT_EQ(output.state, ControlState::PRONE_ENABLED);
    EXPECT_TRUE(output.request_hardware_enable);
}

TEST(ControlStateMachineTest, ReferenceStartupAcceptsFirstFreshModeCommand)
{
    StateMachineConfig config{};
    config.require_fresh_joystick_for_enable = true;
    config.stop_on_joystick_loss = true;
    ControlStateMachine fsm(config);
    FsmInput input{};
    input.joystick_neutral = false;

    FsmOutput output = fsm.handle(ControlEvent::ENABLE_REQUEST, input);
    EXPECT_FALSE(output.joystick_rearm_required);
    EXPECT_EQ(output.state, ControlState::PRONE_ENABLED);
}

TEST(ControlStateMachineTest, ReferenceOperatorSequenceUsesStartRbAndLb)
{
    ControlStateMachine fsm;
    FsmInput input{};

    FsmOutput output = fsm.handle(ControlEvent::STAND_REQUEST, input);
    ASSERT_EQ(output.state, ControlState::STANDING_UP);
    EXPECT_TRUE(output.start_pose_interpolation);
    EXPECT_EQ(output.pose_target, PoseTarget::STAND);

    output = fsm.update(FsmInput{true, true, true});
    ASSERT_EQ(output.state, ControlState::STAND_HOLD);

    output = fsm.handle(ControlEvent::TOGGLE_RUN_REQUEST, input);
    ASSERT_EQ(output.state, ControlState::RL_ACTIVE);
    EXPECT_TRUE(output.accept_policy_action);

    output = fsm.handle(ControlEvent::TOGGLE_RUN_REQUEST, input);
    ASSERT_EQ(output.state, ControlState::STANDING_UP);
    EXPECT_TRUE(output.start_pose_interpolation);

    output = fsm.handle(ControlEvent::SIT_REQUEST, input);
    ASSERT_EQ(output.state, ControlState::LYING_DOWN);
    EXPECT_EQ(output.pose_target, PoseTarget::PRONE);

    output = fsm.update(FsmInput{true, true, true});
    EXPECT_EQ(output.state, ControlState::PRONE_ENABLED);
}

TEST(ControlStateMachineTest, ReferenceModeCommandsHonorActuationGate)
{
    ControlStateMachine fsm;
    FsmInput input{};
    input.actuation_permitted = false;

    EXPECT_EQ(fsm.handle(ControlEvent::STAND_REQUEST, input).state,
              ControlState::PRONE_DISABLED);
    EXPECT_EQ(fsm.handle(ControlEvent::SIT_REQUEST, input).state,
              ControlState::PRONE_DISABLED);
}

TEST(ControlStateMachineTest, ActuationGateDropLatchesActiveState)
{
    ControlStateMachine fsm;
    ASSERT_EQ(fsm.handle(ControlEvent::STAND_REQUEST).state,
              ControlState::STANDING_UP);
    ASSERT_EQ(fsm.update(FsmInput{true, true, true}).state,
              ControlState::STAND_HOLD);
    ASSERT_EQ(fsm.handle(ControlEvent::TOGGLE_RUN_REQUEST).state,
              ControlState::RL_ACTIVE);

    FsmInput input{};
    input.actuation_permitted = false;
    const FsmOutput output = fsm.update(input);
    EXPECT_EQ(output.state, ControlState::FAULT_STOP);
    EXPECT_TRUE(output.request_stop);
    EXPECT_FALSE(output.accept_policy_action);
}

TEST(ControlStateMachineTest, UnverifiedActuationCannotEnableHardware)
{
    ControlStateMachine fsm;
    FsmInput input{};
    input.actuation_permitted = false;
    const FsmOutput output =
        fsm.handle(ControlEvent::ENABLE_REQUEST, input);
    EXPECT_EQ(output.state, ControlState::PRONE_DISABLED);
    EXPECT_FALSE(output.request_hardware_enable);
}

TEST(ControlStateMachineTest, StandAndLieTransitionsRequireInterpolationCompletion)
{
    ControlStateMachine fsm;
    enableAndStand(fsm);

    FsmOutput output = fsm.handle(ControlEvent::TOGGLE_RL_REQUEST);
    EXPECT_EQ(output.state, ControlState::RL_ACTIVE);
    EXPECT_TRUE(output.accept_policy_action);
    EXPECT_TRUE(output.reset_policy_context);
    EXPECT_FALSE(output.zero_velocity);

    output = fsm.handle(ControlEvent::TOGGLE_RL_REQUEST);
    EXPECT_EQ(output.state, ControlState::STAND_HOLD);
    EXPECT_FALSE(output.accept_policy_action);
    EXPECT_TRUE(output.reset_policy_context);
    EXPECT_TRUE(output.zero_velocity);

    output = fsm.handle(ControlEvent::TOGGLE_STAND_REQUEST);
    EXPECT_EQ(output.state, ControlState::LYING_DOWN);
    EXPECT_TRUE(output.start_pose_interpolation);
    EXPECT_EQ(output.pose_target, PoseTarget::PRONE);

    output = fsm.update(FsmInput{true, true, false});
    EXPECT_EQ(output.state, ControlState::LYING_DOWN);
    EXPECT_FALSE(output.state_changed);

    output = fsm.update(FsmInput{true, true, true});
    EXPECT_EQ(output.state, ControlState::PRONE_ENABLED);
    EXPECT_FALSE(output.accept_policy_action);
}

TEST(ControlStateMachineTest, AAndBAreIgnoredInUnsafeStates)
{
    ControlStateMachine fsm;
    EXPECT_EQ(fsm.handle(ControlEvent::TOGGLE_RL_REQUEST).state,
              ControlState::PRONE_DISABLED);
    EXPECT_EQ(fsm.handle(ControlEvent::TOGGLE_STAND_REQUEST).state,
              ControlState::PRONE_DISABLED);

    fsm.handle(ControlEvent::ENABLE_REQUEST);
    EXPECT_EQ(fsm.handle(ControlEvent::TOGGLE_RL_REQUEST).state,
              ControlState::PRONE_ENABLED);
    EXPECT_EQ(fsm.handle(ControlEvent::TOGGLE_STAND_REQUEST).state,
              ControlState::STANDING_UP);
    EXPECT_EQ(fsm.handle(ControlEvent::TOGGLE_RL_REQUEST).state,
              ControlState::STANDING_UP);
    EXPECT_EQ(fsm.update(FsmInput{true, true, true}).state,
              ControlState::STAND_HOLD);
    EXPECT_EQ(fsm.handle(ControlEvent::TOGGLE_STAND_REQUEST).state,
              ControlState::LYING_DOWN);
    EXPECT_EQ(fsm.handle(ControlEvent::TOGGLE_RL_REQUEST).state,
              ControlState::LYING_DOWN);
}

TEST(ControlStateMachineTest, DisableAndEmergencyStopAreImmediate)
{
    ControlStateMachine fsm;
    enableAndStand(fsm);
    EXPECT_EQ(fsm.handle(ControlEvent::TOGGLE_RL_REQUEST).state,
              ControlState::RL_ACTIVE);

    FsmOutput output = fsm.handle(ControlEvent::DISABLE_REQUEST);
    EXPECT_EQ(output.state, ControlState::PRONE_DISABLED);
    EXPECT_TRUE(output.request_stop);
    EXPECT_TRUE(output.request_hardware_stop);
    EXPECT_TRUE(output.zero_velocity);
    EXPECT_TRUE(output.reset_policy_context);
    EXPECT_FALSE(output.accept_policy_action);

    output = fsm.handle(ControlEvent::EMERGENCY_STOP);
    EXPECT_EQ(output.state, ControlState::PRONE_DISABLED);
    EXPECT_TRUE(output.request_stop);
}

TEST(ControlStateMachineTest, HardwareFaultIsLatchedAndCannotAutoRecover)
{
    ControlStateMachine fsm;
    enableAndStand(fsm);
    FsmOutput output = fsm.handle(ControlEvent::TOGGLE_RL_REQUEST);
    ASSERT_EQ(output.state, ControlState::RL_ACTIVE);

    output = fsm.update(FsmInput{false, true, false});
    EXPECT_EQ(output.state, ControlState::FAULT_STOP);
    EXPECT_TRUE(output.request_stop);
    EXPECT_FALSE(output.accept_policy_action);

    output = fsm.handle(ControlEvent::ENABLE_REQUEST);
    EXPECT_EQ(output.state, ControlState::FAULT_STOP);
    EXPECT_FALSE(output.request_hardware_enable);
    output = fsm.handle(ControlEvent::DISABLE_REQUEST);
    EXPECT_EQ(output.state, ControlState::FAULT_STOP);
    EXPECT_TRUE(output.request_stop);
}

TEST(ControlStateMachineTest, GenerationInvalidatesPolicyAcrossModeChanges)
{
    ControlStateMachine fsm;
    const std::uint64_t disabled_generation = fsm.generation();
    enableAndStand(fsm);
    const std::uint64_t stand_generation = fsm.generation();
    EXPECT_GT(stand_generation, disabled_generation);

    FsmOutput output = fsm.handle(ControlEvent::TOGGLE_RL_REQUEST);
    const std::uint64_t rl_generation = output.generation;
    EXPECT_GT(rl_generation, stand_generation);
    EXPECT_TRUE(output.reset_policy_context);

    output = fsm.handle(ControlEvent::TOGGLE_RL_REQUEST);
    EXPECT_EQ(output.state, ControlState::STAND_HOLD);
    EXPECT_GT(output.generation, rl_generation);
    EXPECT_TRUE(output.reset_policy_context);
}

TEST(ControlStateMachineTest, EveryLifecycleStateHasExplicitIllegalEventBehavior)
{
    ControlStateMachine fsm;
    const FsmInput healthy = healthyInput();

    // PRONE_DISABLED: only the enable chord is accepted.
    const std::uint64_t disabled_generation = fsm.generation();
    EXPECT_EQ(fsm.handle(ControlEvent::TOGGLE_STAND_REQUEST, healthy).state,
              ControlState::PRONE_DISABLED);
    EXPECT_EQ(fsm.handle(ControlEvent::TOGGLE_RL_REQUEST, healthy).state,
              ControlState::PRONE_DISABLED);
    EXPECT_EQ(fsm.generation(), disabled_generation);

    ASSERT_EQ(fsm.handle(ControlEvent::ENABLE_REQUEST, healthy).state,
              ControlState::PRONE_ENABLED);
    // PRONE_ENABLED: RL cannot be entered before a completed stand.
    const std::uint64_t enabled_generation = fsm.generation();
    EXPECT_EQ(fsm.handle(ControlEvent::TOGGLE_RL_REQUEST, healthy).state,
              ControlState::PRONE_ENABLED);
    EXPECT_EQ(fsm.generation(), enabled_generation);

    ASSERT_EQ(fsm.handle(ControlEvent::TOGGLE_STAND_REQUEST, healthy).state,
              ControlState::STANDING_UP);
    // STANDING_UP and LYING_DOWN reject both mode toggles while in motion.
    const std::uint64_t standing_up_generation = fsm.generation();
    EXPECT_EQ(fsm.handle(ControlEvent::TOGGLE_STAND_REQUEST, healthy).state,
              ControlState::STANDING_UP);
    EXPECT_EQ(fsm.handle(ControlEvent::TOGGLE_RL_REQUEST, healthy).state,
              ControlState::STANDING_UP);
    EXPECT_EQ(fsm.generation(), standing_up_generation);
    EXPECT_EQ(fsm.update(FsmInput{true, true, false}).state,
              ControlState::STANDING_UP);

    ASSERT_EQ(fsm.update(FsmInput{true, true, true}).state,
              ControlState::STAND_HOLD);
    ASSERT_EQ(fsm.handle(ControlEvent::TOGGLE_STAND_REQUEST, healthy).state,
              ControlState::LYING_DOWN);
    const std::uint64_t lying_down_generation = fsm.generation();
    EXPECT_EQ(fsm.handle(ControlEvent::TOGGLE_STAND_REQUEST, healthy).state,
              ControlState::LYING_DOWN);
    EXPECT_EQ(fsm.handle(ControlEvent::TOGGLE_RL_REQUEST, healthy).state,
              ControlState::LYING_DOWN);
    EXPECT_EQ(fsm.generation(), lying_down_generation);
    EXPECT_EQ(fsm.update(FsmInput{true, true, false}).state,
              ControlState::LYING_DOWN);
    ASSERT_EQ(fsm.update(FsmInput{true, true, true}).state,
              ControlState::PRONE_ENABLED);

    // The fault state is latched. User requests cannot bypass re-enable.
    ASSERT_EQ(fsm.handle(ControlEvent::HARDWARE_FAULT, healthy).state,
              ControlState::FAULT_STOP);
    const std::uint64_t fault_generation = fsm.generation();
    EXPECT_EQ(fsm.handle(ControlEvent::ENABLE_REQUEST, healthy).state,
              ControlState::FAULT_STOP);
    EXPECT_EQ(fsm.handle(ControlEvent::TOGGLE_STAND_REQUEST, healthy).state,
              ControlState::FAULT_STOP);
    EXPECT_EQ(fsm.handle(ControlEvent::TOGGLE_RL_REQUEST, healthy).state,
              ControlState::FAULT_STOP);
    EXPECT_EQ(fsm.generation(), fault_generation);
}

TEST(ControlStateMachineTest, GenerationIsMonotonicAcrossAllSafetyEdges)
{
    ControlStateMachine fsm;
    const FsmInput healthy = healthyInput();
    std::uint64_t previous_generation = fsm.generation();

    auto expectNewGeneration = [&](const FsmOutput& output) {
        EXPECT_GT(output.generation, previous_generation);
        previous_generation = output.generation;
    };

    expectNewGeneration(fsm.handle(ControlEvent::ENABLE_REQUEST, healthy));
    expectNewGeneration(fsm.handle(ControlEvent::TOGGLE_STAND_REQUEST, healthy));
    expectNewGeneration(fsm.update(FsmInput{true, true, true}));
    expectNewGeneration(fsm.handle(ControlEvent::TOGGLE_RL_REQUEST, healthy));
    expectNewGeneration(fsm.handle(ControlEvent::TOGGLE_RL_REQUEST, healthy));
    expectNewGeneration(fsm.handle(ControlEvent::TOGGLE_STAND_REQUEST, healthy));
    expectNewGeneration(fsm.update(FsmInput{true, true, true}));
    expectNewGeneration(fsm.handle(ControlEvent::DISABLE_REQUEST, healthy));
}

TEST(ControlStateMachineTest, DisableStopsImmediatelyFromEveryControlState)
{
    const FsmInput healthy = healthyInput();

    ControlStateMachine prone_disabled;
    FsmOutput output = prone_disabled.handle(ControlEvent::DISABLE_REQUEST,
                                             healthy);
    EXPECT_EQ(output.state, ControlState::PRONE_DISABLED);
    EXPECT_TRUE(output.request_stop);

    ControlStateMachine prone_enabled;
    ASSERT_EQ(prone_enabled.handle(ControlEvent::ENABLE_REQUEST, healthy).state,
              ControlState::PRONE_ENABLED);
    output = prone_enabled.handle(ControlEvent::DISABLE_REQUEST, healthy);
    EXPECT_EQ(output.state, ControlState::PRONE_DISABLED);
    EXPECT_TRUE(output.request_hardware_stop);

    ControlStateMachine standing_up;
    standing_up.handle(ControlEvent::ENABLE_REQUEST, healthy);
    ASSERT_EQ(standing_up.handle(ControlEvent::TOGGLE_STAND_REQUEST, healthy).state,
              ControlState::STANDING_UP);
    output = standing_up.handle(ControlEvent::DISABLE_REQUEST, healthy);
    EXPECT_EQ(output.state, ControlState::PRONE_DISABLED);
    EXPECT_TRUE(output.request_stop);

    ControlStateMachine stand_hold;
    stand_hold.handle(ControlEvent::ENABLE_REQUEST, healthy);
    stand_hold.handle(ControlEvent::TOGGLE_STAND_REQUEST, healthy);
    ASSERT_EQ(stand_hold.update(FsmInput{true, true, true}).state,
              ControlState::STAND_HOLD);
    output = stand_hold.handle(ControlEvent::DISABLE_REQUEST, healthy);
    EXPECT_EQ(output.state, ControlState::PRONE_DISABLED);
    EXPECT_TRUE(output.request_stop);

    ControlStateMachine rl_active;
    rl_active.handle(ControlEvent::ENABLE_REQUEST, healthy);
    rl_active.handle(ControlEvent::TOGGLE_STAND_REQUEST, healthy);
    rl_active.update(FsmInput{true, true, true});
    ASSERT_EQ(rl_active.handle(ControlEvent::TOGGLE_RL_REQUEST, healthy).state,
              ControlState::RL_ACTIVE);
    output = rl_active.handle(ControlEvent::DISABLE_REQUEST, healthy);
    EXPECT_EQ(output.state, ControlState::PRONE_DISABLED);
    EXPECT_TRUE(output.request_stop);
    EXPECT_TRUE(output.reset_policy_context);

    ControlStateMachine lying_down;
    lying_down.handle(ControlEvent::ENABLE_REQUEST, healthy);
    lying_down.handle(ControlEvent::TOGGLE_STAND_REQUEST, healthy);
    lying_down.update(FsmInput{true, true, true});
    ASSERT_EQ(lying_down.handle(ControlEvent::TOGGLE_STAND_REQUEST, healthy).state,
              ControlState::LYING_DOWN);
    output = lying_down.handle(ControlEvent::DISABLE_REQUEST, healthy);
    EXPECT_EQ(output.state, ControlState::PRONE_DISABLED);
    EXPECT_TRUE(output.request_stop);

    ControlStateMachine fault_stop;
    fault_stop.handle(ControlEvent::HARDWARE_FAULT, healthy);
    ASSERT_EQ(fault_stop.state(), ControlState::FAULT_STOP);
    output = fault_stop.handle(ControlEvent::DISABLE_REQUEST, healthy);
    EXPECT_EQ(output.state, ControlState::FAULT_STOP);
    EXPECT_TRUE(output.request_stop);
}

}  // namespace quadruped_fsm

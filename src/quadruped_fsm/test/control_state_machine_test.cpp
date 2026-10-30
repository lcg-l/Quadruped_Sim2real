#include <gtest/gtest.h>

#include <array>
#include <utility>
#include "quadruped_fsm/control_state_machine.h"

namespace quadruped_fsm {
namespace {
void enableAndStand(ControlStateMachine& fsm) {
    auto output = fsm.handle(ControlEvent::STAND_REQUEST);
    ASSERT_EQ(output.state, ControlState::STANDING_UP);
    EXPECT_TRUE(output.start_pose_interpolation);
    EXPECT_EQ(output.pose_target, PoseTarget::STAND);
    ASSERT_EQ(fsm.update(FsmInput{true, true, true}).state, ControlState::STAND_HOLD);
}
void enterState(ControlStateMachine& fsm, ControlState state) {
    switch (state) {
        case ControlState::PRONE_DISABLED: return;
        case ControlState::PRONE_ENABLED:
            fsm.handle(ControlEvent::SIT_REQUEST);
            fsm.update(FsmInput{true, true, true}); return;
        case ControlState::STANDING_UP: fsm.handle(ControlEvent::STAND_REQUEST); return;
        case ControlState::STAND_HOLD: enableAndStand(fsm); return;
        case ControlState::RL_ACTIVE:
            enableAndStand(fsm); fsm.handle(ControlEvent::TOGGLE_RUN_REQUEST); return;
        case ControlState::LYING_DOWN: fsm.handle(ControlEvent::SIT_REQUEST); return;
        case ControlState::FAULT_STOP: fsm.handle(ControlEvent::HARDWARE_FAULT); return;
        case ControlState::FLIP_ACTIVE:
            enableAndStand(fsm); fsm.handle(ControlEvent::TOGGLE_RUN_REQUEST);
            fsm.handle(ControlEvent::TOGGLE_RUN_REQUEST); return;
    }
}
constexpr ControlState states[] = {ControlState::PRONE_DISABLED, ControlState::PRONE_ENABLED,
    ControlState::STANDING_UP, ControlState::STAND_HOLD, ControlState::RL_ACTIVE,
    ControlState::LYING_DOWN, ControlState::FAULT_STOP, ControlState::FLIP_ACTIVE};
}
TEST(ControlStateMachineTest, InitialStateIsProneAndDisabled) {
    ControlStateMachine fsm;
    auto output = fsm.update();
    EXPECT_EQ(output.state, ControlState::PRONE_DISABLED);
    EXPECT_FALSE(output.accept_policy_action);
    EXPECT_TRUE(output.zero_velocity);
    EXPECT_FALSE(output.request_stop);
}
TEST(ControlStateMachineTest, SitFromIdleInterpolatesBeforeHolding) {
    ControlStateMachine fsm;
    auto generation = fsm.generation();
    auto output = fsm.handle(ControlEvent::SIT_REQUEST);
    EXPECT_EQ(output.state, ControlState::LYING_DOWN);
    EXPECT_TRUE(output.start_pose_interpolation);
    EXPECT_EQ(output.pose_target, PoseTarget::PRONE);
    EXPECT_GT(output.generation, generation);
    EXPECT_EQ(fsm.update().state, ControlState::LYING_DOWN);
    EXPECT_EQ(fsm.update(FsmInput{true, true, true}).state, ControlState::PRONE_ENABLED);
}
TEST(ControlStateMachineTest, PoweredRequestsRequireHealthAndActuation) {
    for (auto event : {ControlEvent::STAND_REQUEST, ControlEvent::SIT_REQUEST}) {
        for (int failure = 0; failure < 4; ++failure) {
            StateMachineConfig config;
            config.require_healthy_imu_for_enable = true;
            config.require_fresh_joystick_for_enable = true;
            ControlStateMachine fsm(config);
            FsmInput input;
            if (failure == 0) input.motor_feedback_healthy = false;
            if (failure == 1) input.imu_healthy = false;
            if (failure == 2) input.actuation_permitted = false;
            if (failure == 3) input.joystick_fresh = false;
            auto output = fsm.handle(event, input);
            EXPECT_EQ(output.state, ControlState::PRONE_DISABLED);
            EXPECT_FALSE(output.start_pose_interpolation);
        }
    }
}
TEST(ControlStateMachineTest, StartupAcceptsFirstFreshModeCommand) {
    StateMachineConfig config;
    config.require_fresh_joystick_for_enable = true;
    config.sit_on_joystick_loss = true;
    ControlStateMachine fsm(config);
    EXPECT_EQ(fsm.handle(ControlEvent::STAND_REQUEST).state, ControlState::STANDING_UP);
}
TEST(ControlStateMachineTest, OperatorSequenceUsesStartRbAndLb) {
    ControlStateMachine fsm;
    enableAndStand(fsm);
    auto output = fsm.handle(ControlEvent::TOGGLE_RUN_REQUEST);
    ASSERT_EQ(output.state, ControlState::RL_ACTIVE);
    EXPECT_TRUE(output.accept_policy_action);
    EXPECT_TRUE(output.reset_policy_context);
    EXPECT_FALSE(output.zero_velocity);
    output = fsm.handle(ControlEvent::TOGGLE_RUN_REQUEST);
    ASSERT_EQ(output.state, ControlState::FLIP_ACTIVE);
    EXPECT_FALSE(output.start_pose_interpolation);
    EXPECT_TRUE(output.reset_policy_context);
    EXPECT_TRUE(output.zero_velocity);
    output = fsm.handle(ControlEvent::TOGGLE_RUN_REQUEST);
    ASSERT_EQ(output.state, ControlState::RL_ACTIVE);
    EXPECT_TRUE(output.reset_policy_context);
    output = fsm.handle(ControlEvent::SIT_REQUEST);
    ASSERT_EQ(output.state, ControlState::LYING_DOWN);
    EXPECT_EQ(output.pose_target, PoseTarget::PRONE);
    EXPECT_EQ(fsm.update().state, ControlState::LYING_DOWN);
    EXPECT_EQ(fsm.update(FsmInput{true, true, true}).state, ControlState::PRONE_ENABLED);
}
TEST(ControlStateMachineTest, RunToggleOnlyAcceptsStandingOrRun) {
    for (auto state : states) {
        ControlStateMachine fsm;
        enterState(fsm, state);
        ASSERT_EQ(fsm.state(), state);
        auto expected = state;
        if (state == ControlState::STAND_HOLD || state == ControlState::STANDING_UP)
            expected = ControlState::RL_ACTIVE;
        if (state == ControlState::RL_ACTIVE) expected = ControlState::FLIP_ACTIVE;
        if (state == ControlState::FLIP_ACTIVE) expected = ControlState::RL_ACTIVE;
        EXPECT_EQ(fsm.handle(ControlEvent::TOGGLE_RUN_REQUEST).state, expected);
    }
}
TEST(ControlStateMachineTest, RepeatedPoseRequestsDoNotRestartInterpolation) {
    for (auto event : {ControlEvent::STAND_REQUEST, ControlEvent::SIT_REQUEST}) {
        ControlStateMachine fsm;
        ASSERT_TRUE(fsm.handle(event).start_pose_interpolation);
        const auto generation = fsm.generation();
        EXPECT_FALSE(fsm.handle(event).start_pose_interpolation);
        EXPECT_EQ(fsm.generation(), generation);
        fsm.update(FsmInput{true, true, true});
        EXPECT_FALSE(fsm.handle(event).state_changed);
    }
}
TEST(ControlStateMachineTest, DisableAndEmergencyStopFromEveryState) {
    for (auto state : states) {
        for (auto event : {ControlEvent::DISABLE_REQUEST, ControlEvent::EMERGENCY_STOP}) {
            ControlStateMachine fsm;
            enterState(fsm, state);
            auto generation = fsm.generation();
            auto output = fsm.handle(event);
            EXPECT_EQ(output.state, state == ControlState::FAULT_STOP ? state : ControlState::PRONE_DISABLED);
            EXPECT_GT(output.generation, generation);
            EXPECT_TRUE(output.request_stop);
            EXPECT_TRUE(output.zero_velocity);
            EXPECT_FALSE(output.accept_policy_action);
        }
    }
}
TEST(ControlStateMachineTest, HealthFaultsLatchEveryPoweredState) {
    for (auto state : states) {
        if (state == ControlState::PRONE_DISABLED || state == ControlState::FAULT_STOP) continue;
        for (int failure = 0; failure < 3; ++failure) {
            ControlStateMachine fsm;
            enterState(fsm, state);
            FsmInput input;
            if (failure == 0) input.motor_feedback_healthy = false;
            if (failure == 1) input.imu_healthy = false;
            if (failure == 2) input.actuation_permitted = false;
            auto output = fsm.update(input);
            EXPECT_EQ(output.state, ControlState::FAULT_STOP);
            EXPECT_TRUE(output.request_stop);
            for (auto event : {ControlEvent::STAND_REQUEST, ControlEvent::SIT_REQUEST,
                               ControlEvent::TOGGLE_RUN_REQUEST, ControlEvent::DISABLE_REQUEST})
                EXPECT_EQ(fsm.handle(event).state, ControlState::FAULT_STOP);
        }
    }
}
TEST(ControlStateMachineTest, GenerationIsMonotonicAcrossModeChanges) {
    ControlStateMachine fsm;
    auto generation = fsm.generation();
    auto changed = [&](FsmOutput output) {
        EXPECT_GT(output.generation, generation); generation = output.generation;
    };
    changed(fsm.handle(ControlEvent::STAND_REQUEST));
    changed(fsm.update(FsmInput{true, true, true}));
    changed(fsm.handle(ControlEvent::TOGGLE_RUN_REQUEST));
    changed(fsm.handle(ControlEvent::TOGGLE_RUN_REQUEST));
    changed(fsm.handle(ControlEvent::SIT_REQUEST));
    changed(fsm.update(FsmInput{true, true, true}));
    changed(fsm.handle(ControlEvent::DISABLE_REQUEST));
}
}  // 命名空间结束：quadruped_fsm

namespace quadruped_fsm {
TEST(ControlStateMachineTest, FlipModeArmsWithRunToggleAndBackflipStartsInsideFlip) {
    ControlStateMachine fsm;
    enableAndStand(fsm);
    ASSERT_EQ(fsm.handle(ControlEvent::TOGGLE_RUN_REQUEST).state, ControlState::RL_ACTIVE);
    auto output = fsm.handle(ControlEvent::TOGGLE_RUN_REQUEST);
    ASSERT_EQ(output.state, ControlState::FLIP_ACTIVE);
    EXPECT_TRUE(output.reset_policy_context);
    EXPECT_EQ(output.flip_motion, FlipMotion::NONE);

    output = fsm.handle(ControlEvent::BACK_FLIP_REQUEST);
    EXPECT_EQ(output.state, ControlState::FLIP_ACTIVE);
    EXPECT_EQ(output.flip_motion, FlipMotion::BACK);
    EXPECT_FALSE(output.state_changed);
    EXPECT_EQ(fsm.handle(ControlEvent::BACK_FLIP_REQUEST).flip_motion, FlipMotion::NONE);
}
TEST(ControlStateMachineTest, FourFlipDirectionsStartInFlipMode) {
    ControlStateMachine fsm;
    enableAndStand(fsm);
    fsm.handle(ControlEvent::TOGGLE_RUN_REQUEST);
    ASSERT_EQ(fsm.handle(ControlEvent::TOGGLE_RUN_REQUEST).state, ControlState::FLIP_ACTIVE);
    const std::array<std::pair<ControlEvent, FlipMotion>, 4> requests{{
        {ControlEvent::FRONT_FLIP_REQUEST, FlipMotion::FRONT},
        {ControlEvent::LEFT_FLIP_REQUEST, FlipMotion::LEFT},
        {ControlEvent::RIGHT_FLIP_REQUEST, FlipMotion::RIGHT},
        {ControlEvent::BACK_FLIP_REQUEST, FlipMotion::BACK}}};
    for (const auto& request : requests) {
        ControlStateMachine direction_fsm;
        enableAndStand(direction_fsm);
        direction_fsm.handle(ControlEvent::TOGGLE_RUN_REQUEST);
        ASSERT_EQ(direction_fsm.handle(ControlEvent::TOGGLE_RUN_REQUEST).state,
                  ControlState::FLIP_ACTIVE);
        EXPECT_EQ(direction_fsm.handle(request.first).flip_motion, request.second);
        EXPECT_EQ(direction_fsm.state(), ControlState::FLIP_ACTIVE);
    }
}
TEST(ControlStateMachineTest, CompletedBackflipReturnsToFlipMode) {
    ControlStateMachine fsm;
    enableAndStand(fsm);
    fsm.handle(ControlEvent::TOGGLE_RUN_REQUEST);
    fsm.handle(ControlEvent::TOGGLE_RUN_REQUEST);
    ASSERT_EQ(fsm.handle(ControlEvent::BACK_FLIP_REQUEST).flip_motion, FlipMotion::BACK);
    FsmInput input;
    input.flip_finished = true;
    auto output = fsm.update(input);
    EXPECT_EQ(output.state, ControlState::FLIP_ACTIVE);
    EXPECT_TRUE(output.flip_motion_finished);
    EXPECT_FALSE(output.accept_policy_action);
}

}  // namespace quadruped_fsm

namespace quadruped_fsm {
namespace {
StateMachineConfig sitOnLossConfig() {
    StateMachineConfig config;
    config.require_fresh_joystick_for_enable = true;
    config.sit_on_joystick_loss = true;
    return config;
}
}
TEST(ControlStateMachineTest, LossLowersFromRunAndCompletesWithoutJoystick) {
    ControlStateMachine fsm(sitOnLossConfig());
    FsmInput input;
    fsm.handle(ControlEvent::STAND_REQUEST, input);
    input.interpolation_finished = true;
    fsm.update(input);
    input.interpolation_finished = false;
    ASSERT_EQ(fsm.handle(ControlEvent::TOGGLE_RUN_REQUEST, input).state, ControlState::RL_ACTIVE);
    input.joystick_fresh = false;
    auto output = fsm.update(input);
    EXPECT_EQ(output.state, ControlState::LYING_DOWN);
    EXPECT_TRUE(output.start_pose_interpolation);
    EXPECT_EQ(output.pose_target, PoseTarget::PRONE);
    EXPECT_TRUE(output.reset_policy_context);
    EXPECT_TRUE(output.zero_velocity);
    EXPECT_FALSE(output.request_stop);
    EXPECT_FALSE(fsm.update(input).start_pose_interpolation);
    input.interpolation_finished = true;
    EXPECT_EQ(fsm.update(input).state, ControlState::PRONE_ENABLED);
    EXPECT_EQ(fsm.update(input).state, ControlState::PRONE_ENABLED);
    EXPECT_EQ(fsm.handle(ControlEvent::STAND_REQUEST, input).state, ControlState::PRONE_ENABLED);
    input.joystick_fresh = true;
    EXPECT_EQ(fsm.handle(ControlEvent::STAND_REQUEST, input).state, ControlState::STANDING_UP);
}
TEST(ControlStateMachineTest, LossDuringStandLowersAndHomeOverridesSit) {
    ControlStateMachine fsm(sitOnLossConfig());
    FsmInput input;
    fsm.handle(ControlEvent::STAND_REQUEST, input);
    input.joystick_fresh = false;
    EXPECT_EQ(fsm.update(input).state, ControlState::LYING_DOWN);
    auto output = fsm.handle(ControlEvent::EMERGENCY_STOP, input);
    EXPECT_EQ(output.state, ControlState::PRONE_DISABLED);
    EXPECT_TRUE(output.request_stop);
    EXPECT_EQ(fsm.update(input).state, ControlState::PRONE_DISABLED);
}
TEST(ControlStateMachineTest, LossNeverEnablesIdleAndFaultsStillStop) {
    ControlStateMachine idle(sitOnLossConfig());
    FsmInput input;
    input.joystick_fresh = false;
    EXPECT_EQ(idle.update(input).state, ControlState::PRONE_DISABLED);
    for (bool motor_fault : {false, true}) {
        ControlStateMachine fsm(sitOnLossConfig());
        input = FsmInput{};
        fsm.handle(ControlEvent::STAND_REQUEST, input);
        input.joystick_fresh = false;
        if (motor_fault) input.motor_feedback_healthy = false;
        else input.imu_healthy = false;
        auto output = fsm.update(input);
        EXPECT_EQ(output.state, ControlState::FAULT_STOP);
        EXPECT_TRUE(output.request_stop);
        EXPECT_FALSE(output.start_pose_interpolation);
    }
}
TEST(ControlStateMachineTest, LossDuringFlipLowersAfterLandingEvenIfReconnected) {
    for (bool reconnect : {false, true}) {
        ControlStateMachine fsm(sitOnLossConfig());
        FsmInput input;
        fsm.handle(ControlEvent::STAND_REQUEST, input);
        fsm.handle(ControlEvent::TOGGLE_RUN_REQUEST, input);
        ASSERT_EQ(fsm.handle(ControlEvent::TOGGLE_RUN_REQUEST, input).state, ControlState::FLIP_ACTIVE);
        ASSERT_EQ(fsm.handle(ControlEvent::BACK_FLIP_REQUEST, input).state, ControlState::FLIP_ACTIVE);
        input.joystick_fresh = false;
        EXPECT_EQ(fsm.update(input).state, ControlState::FLIP_ACTIVE);
        input.joystick_fresh = reconnect;
        input.flip_finished = true;
        auto output = fsm.update(input);
        EXPECT_EQ(output.state, ControlState::LYING_DOWN);
        EXPECT_TRUE(output.start_pose_interpolation);
        EXPECT_FALSE(output.accept_policy_action);
    }
}
TEST(ControlStateMachineTest, HomeAndHardwareFaultInterruptFlipDespiteJoystickLoss) {
    for (auto event : {ControlEvent::EMERGENCY_STOP, ControlEvent::HARDWARE_FAULT}) {
        ControlStateMachine fsm(sitOnLossConfig());
        FsmInput input;
        fsm.handle(ControlEvent::STAND_REQUEST, input);
        fsm.handle(ControlEvent::TOGGLE_RUN_REQUEST, input);
        fsm.handle(ControlEvent::LEFT_FLIP_REQUEST, input);
        input.joystick_fresh = false;
        auto output = fsm.handle(event, input);
        EXPECT_TRUE(output.request_stop);
        EXPECT_NE(output.state, ControlState::FLIP_ACTIVE);
        EXPECT_FALSE(output.start_pose_interpolation);
    }
}
}

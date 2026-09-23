#include <gtest/gtest.h>

#include <limits>

#include "quadruped_deploy/command_limiter.h"

namespace
{

using quadruped_deploy::CommandAction;
using quadruped_deploy::CommandJointArray;
using quadruped_deploy::PolicyCommandLimits;

PolicyCommandLimits limits()
{
    PolicyCommandLimits result{};
    result.joint_lower.fill(-2.0);
    result.joint_upper.fill(2.0);
    return result;
}

TEST(CommandLimiterTest, LimitsActionAndTargetRateAndReportsExecutedAction)
{
    PolicyCommandLimits config = limits();
    config.max_action_rate_per_second = 10.0;
    config.max_target_rate_rad_per_second = 1.0;
    CommandAction raw{};
    raw.fill(10.0F);
    CommandAction previous_action{};
    CommandJointArray previous_target{};
    CommandJointArray default_position{};
    CommandJointArray action_scale{};
    action_scale.fill(0.5);
    CommandAction limited_action{};
    CommandJointArray limited_target{};

    ASSERT_TRUE(quadruped_deploy::limitPolicyCommand(
        raw, previous_action, previous_target, default_position, action_scale,
        config, limited_action, limited_target));
    EXPECT_NEAR(limited_target[0], 0.02, 1.0e-9);
    EXPECT_NEAR(limited_action[0], 0.04, 1.0e-6);
}

TEST(CommandLimiterTest, RejectsNonFinitePolicyAction)
{
    PolicyCommandLimits config = limits();
    CommandAction raw{};
    raw[3] = std::numeric_limits<float>::quiet_NaN();
    CommandAction previous_action{};
    CommandJointArray previous_target{};
    CommandJointArray default_position{};
    CommandJointArray action_scale{};
    action_scale.fill(0.5);
    CommandAction limited_action{};
    CommandJointArray limited_target{};
    std::string error;

    EXPECT_FALSE(quadruped_deploy::limitPolicyCommand(
        raw, previous_action, previous_target, default_position, action_scale,
        config, limited_action, limited_target, &error));
    EXPECT_NE(error.find("index 3"), std::string::npos);
}

TEST(CommandLimiterTest, ClampsMagnitudeAndJointMarginAndReconstructsExecutedAction)
{
    PolicyCommandLimits config = limits();
    config.policy_period_seconds = 1.0;
    config.max_action_magnitude = 0.5;
    config.max_action_rate_per_second = 100.0;
    config.max_target_rate_rad_per_second = 100.0;
    config.joint_limit_margin_rad = 0.1;
    config.joint_lower.fill(-1.0);
    config.joint_upper.fill(1.0);

    CommandAction raw{};
    raw.fill(10.0F);
    raw[1] = -10.0F;
    CommandAction previous_action{};
    CommandJointArray previous_target{};
    CommandJointArray default_position{};
    CommandJointArray action_scale{};
    action_scale.fill(4.0);
    CommandAction executed_action{};
    CommandJointArray target{};
    std::string error;

    ASSERT_TRUE(quadruped_deploy::limitPolicyCommand(
        raw, previous_action, previous_target, default_position, action_scale,
        config, executed_action, target, &error)) << error;
    EXPECT_DOUBLE_EQ(target[0], 0.9);
    EXPECT_DOUBLE_EQ(target[1], -0.9);
    EXPECT_FLOAT_EQ(executed_action[0], 0.225F);
    EXPECT_FLOAT_EQ(executed_action[1], -0.225F);
    EXPECT_NE(executed_action[0], 0.5F);
}

TEST(CommandLimiterTest, ValidatesPoseAndGainCeilings)
{
    CommandJointArray lower{};
    CommandJointArray upper{};
    lower.fill(-1.0);
    upper.fill(1.0);
    CommandJointArray pose{};
    EXPECT_TRUE(quadruped_deploy::poseWithinJointLimits(
        pose, lower, upper));
    pose[4] = 1.01;
    EXPECT_FALSE(quadruped_deploy::poseWithinJointLimits(
        pose, lower, upper));

    CommandJointArray kp{};
    CommandJointArray kd{};
    kp.fill(20.0);
    kd.fill(1.0);
    EXPECT_TRUE(quadruped_deploy::gainsWithinLimits(kp, kd, 25.0, 2.0));
    kp[7] = 25.1;
    EXPECT_FALSE(quadruped_deploy::gainsWithinLimits(kp, kd, 25.0, 2.0));
}

}  // namespace

#include <gtest/gtest.h>

#include "quadruped_deploy/motor_feedback_safety.h"

namespace
{

TEST(RobotBackendSafetyTest,
     RejectsUnverifiedFeedbackModeAndUnexpectedVerifiedMode)
{
    std::array<bool, 256U> allowed_modes{};
    std::string error;
    EXPECT_FALSE(quadruped_deploy::motorFeedbackStatusHealthy(
        12U, 0U, 0, 0, false, allowed_modes, &error));
    EXPECT_NE(error.find("not verified"), std::string::npos);

    EXPECT_FALSE(quadruped_deploy::motorFeedbackStatusHealthy(
        12U, 0U, 0, 0, true, allowed_modes, &error));
    EXPECT_NE(error.find("disallowed"), std::string::npos);
    allowed_modes[12U] = true;
    EXPECT_TRUE(quadruped_deploy::motorFeedbackStatusHealthy(
        12U, 0U, 0, 0, true, allowed_modes, &error));
}

TEST(RobotBackendSafetyTest, RejectsFaultAndSdkLimitLatches)
{
    std::array<bool, 256U> allowed_modes{};
    allowed_modes[7U] = true;
    EXPECT_FALSE(quadruped_deploy::motorFeedbackStatusHealthy(
        7U, 2U, 0, 0, true, allowed_modes));
    EXPECT_FALSE(quadruped_deploy::motorFeedbackStatusHealthy(
        7U, 0U, 0, 1, true, allowed_modes));
    EXPECT_FALSE(quadruped_deploy::motorFeedbackStatusHealthy(
        7U, 0U, -1, 0, true, allowed_modes));
}

}  // namespace

#include <cmath>
#include <limits>

#include <gtest/gtest.h>

#include "quadruped_policy/observation_builder.h"

namespace quadruped_policy
{
namespace
{

ObservationInput sampleInput()
{
    ObservationInput input;
    input.base_angular_velocity = {10.0F, -2.0F, 0.75F};
    input.projected_gravity = {0.1F, 0.2F, -0.97F};
    input.command = {0.3F, -0.4F, 0.2F};
    for (std::size_t i = 0; i < kNumJoints; ++i) {
        input.joint_position[i] = kDefaultJointPosition[i] +
                                  static_cast<float>(i) * 0.01F;
        input.joint_velocity[i] = static_cast<float>(i) * -0.02F;
        input.last_action[i] = static_cast<float>(i) * 0.03F;
    }
    input.policy_time = 0.15;
    return input;
}

}  // namespace

TEST(ObservationBuilderTest, EmitsTheTrainingTermOrderAndNoExtraScaling)
{
    const ObservationFrame frame = ObservationBuilder().build(sampleInput());

    EXPECT_FLOAT_EQ(frame[0], 10.0F);
    EXPECT_FLOAT_EQ(frame[1], -2.0F);
    EXPECT_FLOAT_EQ(frame[2], 0.75F);
    EXPECT_FLOAT_EQ(frame[3], 0.1F);
    EXPECT_FLOAT_EQ(frame[5], -0.97F);
    EXPECT_FLOAT_EQ(frame[6], 0.3F);
    EXPECT_FLOAT_EQ(frame[8], 0.2F);

    // 0.15 / 0.6 is one quarter of a cycle.
    EXPECT_NEAR(frame[9], 1.0F, 1.0e-6F);
    EXPECT_NEAR(frame[10], 0.0F, 1.0e-6F);

    EXPECT_FLOAT_EQ(frame[11], 0.0F);
    EXPECT_NEAR(frame[12], 0.01F, 1.0e-6F);
    EXPECT_FLOAT_EQ(frame[23], 0.0F);
    EXPECT_FLOAT_EQ(frame[24], -0.02F);
    EXPECT_FLOAT_EQ(frame[35], 0.0F);
    EXPECT_FLOAT_EQ(frame[36], 0.03F);
    EXPECT_TRUE(allFinite(frame));
}

TEST(ObservationBuilderTest, StaticCommandZerosPhaseAtTheInclusiveThreshold)
{
    ObservationInput input = sampleInput();
    input.command = {0.1F, 0.0F, 0.0F};
    const ObservationFrame frame = ObservationBuilder().build(input);
    EXPECT_FLOAT_EQ(frame[9], 0.0F);
    EXPECT_FLOAT_EQ(frame[10], 0.0F);
}

TEST(ObservationBuilderTest, PhaseWrapsUsingElapsedTime)
{
    ObservationInput input = sampleInput();
    input.policy_time = 0.75;  // Equivalent to 0.15 modulo 0.6.
    const ObservationFrame wrapped = ObservationBuilder().build(input);
    EXPECT_NEAR(wrapped[9], 1.0F, 1.0e-6F);
    EXPECT_NEAR(wrapped[10], 0.0F, 1.0e-6F);
}

TEST(ObservationBuilderTest, TryBuildRejectsNonFiniteSensorData)
{
    ObservationInput input = sampleInput();
    input.joint_velocity[4] = std::numeric_limits<float>::quiet_NaN();
    ObservationFrame frame{};
    std::string error;
    EXPECT_FALSE(ObservationBuilder().tryBuild(input, frame, &error));
    EXPECT_NE(error.find("non-finite"), std::string::npos);
}

TEST(ObservationBuilderTest, ConstructorRejectsInvalidContractParameters)
{
    EXPECT_THROW(ObservationBuilder(0.0F), std::invalid_argument);
    EXPECT_THROW(ObservationBuilder(0.6F, -0.1F), std::invalid_argument);
}

}  // namespace quadruped_policy

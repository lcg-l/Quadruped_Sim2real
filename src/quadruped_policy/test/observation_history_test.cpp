#include <gtest/gtest.h>

#include "quadruped_policy/observation_history.h"

namespace quadruped_policy
{
namespace
{

ObservationFrame constantFrame(float value)
{
    ObservationFrame frame{};
    frame.fill(value);
    return frame;
}

}  // namespace

TEST(ObservationHistoryTest, ResetReplicatesTheFirstFrameSixTimes)
{
    ObservationHistory history;
    const ObservationFrame first = constantFrame(3.0F);
    history.reset(first);

    ASSERT_TRUE(history.initialized());
    const PolicyInput input = history.currentFirst();
    for (const float value : input) {
        EXPECT_FLOAT_EQ(value, 3.0F);
    }
}

TEST(ObservationHistoryTest, PushKeepsCurrentFrameFirst)
{
    ObservationHistory history;
    history.reset(constantFrame(1.0F));
    history.push(constantFrame(2.0F));
    history.push(constantFrame(3.0F));

    const auto frames = history.framesCurrentFirst();
    EXPECT_FLOAT_EQ(frames[0][0], 3.0F);
    EXPECT_FLOAT_EQ(frames[1][0], 2.0F);
    EXPECT_FLOAT_EQ(frames[2][0], 1.0F);
    EXPECT_FLOAT_EQ(frames[5][0], 1.0F);

    const PolicyInput flattened = history.currentFirst();
    EXPECT_FLOAT_EQ(flattened[0], 3.0F);
    EXPECT_FLOAT_EQ(flattened[kSingleObservationSize], 2.0F);
    EXPECT_FLOAT_EQ(flattened[2 * kSingleObservationSize], 1.0F);
}

TEST(ObservationHistoryTest, PushBeforeResetUsesTheRequiredReplicationRule)
{
    ObservationHistory history;
    history.push(constantFrame(8.0F));
    const auto frames = history.framesCurrentFirst();
    for (const auto& frame : frames) {
        EXPECT_FLOAT_EQ(frame[0], 8.0F);
    }
}

TEST(ObservationHistoryTest, ClearRequiresAnewContext)
{
    ObservationHistory history;
    history.reset(constantFrame(1.0F));
    history.clear();
    EXPECT_FALSE(history.initialized());
    EXPECT_THROW(history.currentFirst(), std::logic_error);
}

}  // namespace quadruped_policy

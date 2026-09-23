#include <gtest/gtest.h>

#include <cmath>
#include <limits>

#include "quadruped_fsm/pose_interpolator.h"

namespace quadruped_fsm
{

TEST(PoseInterpolatorTest, SmoothstepHasExactEndpoints)
{
    JointArray from{};
    JointArray to{};
    for (std::size_t index = 0U; index < kNumJoints; ++index) {
        from[index] = static_cast<double>(index);
        to[index] = 10.0 + static_cast<double>(index);
    }

    PoseInterpolator interpolator;
    ASSERT_TRUE(interpolator.start(from, to, 3.0));
    EXPECT_EQ(interpolator.sample(0.0), from);
    EXPECT_EQ(interpolator.sample(3.0), to);
    EXPECT_TRUE(interpolator.finished(3.0));
    EXPECT_FALSE(interpolator.finished(2.999));

    const JointArray midpoint = interpolator.sample(1.5);
    for (std::size_t index = 0U; index < kNumJoints; ++index) {
        EXPECT_DOUBLE_EQ(midpoint[index], (from[index] + to[index]) * 0.5);
    }
}

TEST(PoseInterpolatorTest, ClampsOutsideIntervalAndSupportsImmediatePose)
{
    JointArray from{};
    JointArray to{};
    from.fill(-1.0);
    to.fill(2.0);
    PoseInterpolator interpolator;
    ASSERT_TRUE(interpolator.start(from, to, 3.0));
    EXPECT_EQ(interpolator.sample(-1.0), from);
    EXPECT_EQ(interpolator.sample(4.0), to);

    ASSERT_TRUE(interpolator.start(from, to, 0.0));
    EXPECT_EQ(interpolator.sample(0.0), to);
    EXPECT_TRUE(interpolator.finished(0.0));
}

TEST(PoseInterpolatorTest, RejectsInvalidTrajectoryWithoutOverwritingPrevious)
{
    JointArray from{};
    JointArray to{};
    to.fill(1.0);
    PoseInterpolator interpolator;
    ASSERT_TRUE(interpolator.start(from, to, 2.0));
    const JointArray before = interpolator.sample(1.0);

    JointArray invalid = from;
    invalid[4] = std::numeric_limits<double>::quiet_NaN();
    EXPECT_FALSE(interpolator.start(invalid, to, 2.0));
    EXPECT_EQ(interpolator.sample(1.0), before);
    EXPECT_FALSE(interpolator.start(from, to, -1.0));
}

}  // namespace quadruped_fsm

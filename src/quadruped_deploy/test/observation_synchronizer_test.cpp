#include <gtest/gtest.h>

#include <cmath>
#include <limits>

#include "quadruped_deploy/observation_synchronizer.h"

namespace
{

using Sync = quadruped_deploy::ObservationSynchronizer;

void joints(Sync& sync, double time, std::uint64_t sequence,
            double stagger = 0.0, std::uint64_t generation = 1U)
{
    Sync::Joints position{}, velocity{}, received{};
    Sync::Sequences sequences{};
    for (std::size_t i = 0U; i < Sync::kJointCount; ++i) {
        received[i] = time + i * stagger;
        position[i] = i + 2.0 * received[i];
        velocity[i] = 3.0 * received[i];
        sequences[i] = sequence;
    }
    sync.pushJoints(position, velocity, received, sequences, generation);
}

void imu(Sync& sync, double time)
{
    sync.pushImu(time, {time, 2.0 * time, 3.0 * time}, {0.0, 0.0, -1.0});
}

void covered(Sync& sync)
{
    joints(sync, 1.0, 1U, 0.0002);
    joints(sync, 1.02, 2U, 0.0002);
    imu(sync, 1.01);
    imu(sync, 1.03);
}

TEST(ObservationSynchronizerTest, InterpolatesEveryJointAndImuAtOneTime)
{
    Sync sync;
    covered(sync);
    Sync::Frame frame;
    std::string error;
    ASSERT_TRUE(sync.sample(1.04, 0.0, 0.15, frame, &error)) << error;
    EXPECT_DOUBLE_EQ(frame.time, 1.02);
    for (std::size_t i = 0U; i < Sync::kJointCount; ++i) {
        EXPECT_NEAR(frame.position[i], i + 2.0 * frame.time, 1.0e-12);
        EXPECT_NEAR(frame.velocity[i], 3.0 * frame.time, 1.0e-12);
        EXPECT_DOUBLE_EQ(frame.joint_received_at[i], 1.02 + i * 0.0002);
        EXPECT_EQ(frame.joint_sequence[i], 2U);
    }
    for (std::size_t i = 0U; i < 3U; ++i) {
        EXPECT_NEAR(frame.angular_velocity[i], (i + 1.0) * frame.time, 1.0e-12);
    }
    EXPECT_DOUBLE_EQ(frame.imu_received_at, 1.03);
    EXPECT_NEAR(frame.oldest_source_time, 1.0002, 1.0e-12);
    EXPECT_NEAR(frame.max_interpolation_span, 0.02, 1.0e-12);
}

TEST(ObservationSynchronizerTest, SlowImuDeterminesCommonTimeWithoutExtrapolation)
{
    Sync sync;
    joints(sync, 1.0, 1U);
    joints(sync, 1.02, 2U);
    imu(sync, 1.015);
    Sync::Frame frame;
    ASSERT_TRUE(sync.sample(1.03, 0.0, 0.15, frame));
    EXPECT_DOUBLE_EQ(frame.time, 1.015);
    EXPECT_NEAR(frame.position[0], 2.03, 1.0e-12);
    EXPECT_DOUBLE_EQ(frame.angular_velocity[0], 1.015);
}

TEST(ObservationSynchronizerTest, CacheReadsCannotAdvanceOrEvictSensorHistory)
{
    Sync sync;
    joints(sync, 1.0, 1U, 0.0002);
    for (int i = 0; i < 1000; ++i) {
        joints(sync, 1.0, 1U, 0.0002);
    }
    joints(sync, 1.02, 2U, 0.0002);
    imu(sync, 1.01);
    imu(sync, 1.03);
    Sync::Frame frame;
    ASSERT_TRUE(sync.sample(1.04, 0.0, 0.15, frame));
    const auto first = frame;
    imu(sync, 1.05);
    joints(sync, 1.02, 2U, 0.0002);
    std::string error;
    EXPECT_FALSE(sync.sample(1.06, first.time, 0.15, frame, &error));
    EXPECT_EQ(error, "no new common observation time");
    EXPECT_EQ(frame.position, first.position);
    EXPECT_EQ(frame.time, first.time);
}

TEST(ObservationSynchronizerTest, MissingMotorPreventsAnObservation)
{
    Sync sync;
    Sync::Joints position{}, velocity{}, received{};
    Sync::Sequences sequence{};
    received.fill(1.0);
    sequence.fill(1U);
    sequence[7] = 0U;
    sync.pushJoints(position, velocity, received, sequence, 1U);
    imu(sync, 1.0);
    Sync::Frame frame;
    EXPECT_FALSE(sync.sample(1.01, 0.0, 0.15, frame));
    sequence[7] = 1U;
    sync.pushJoints(position, velocity, received, sequence, 1U);
    EXPECT_TRUE(sync.sample(1.01, 0.0, 0.15, frame));
}

TEST(ObservationSynchronizerTest, StartupWaitsForEnclosingSamples)
{
    Sync sync;
    joints(sync, 1.0, 1U, 0.0002);
    imu(sync, 0.99);
    imu(sync, 1.01);
    Sync::Frame frame;
    // Joint 11 has no sample at or before joint 0's latest receive time.
    EXPECT_FALSE(sync.sample(1.015, 0.0, 0.15, frame));
    joints(sync, 1.02, 2U, 0.0002);
    EXPECT_TRUE(sync.sample(1.025, 0.0, 0.15, frame));
    EXPECT_DOUBLE_EQ(frame.time, 1.01);
}

TEST(ObservationSynchronizerTest, StaleStreamCannotBeMaskedByFreshOtherStreams)
{
    Sync sync;
    covered(sync);
    joints(sync, 1.2, 3U);
    Sync::Frame frame;
    EXPECT_FALSE(sync.sample(1.21, 0.0, 0.15, frame));
}

TEST(ObservationSynchronizerTest, RejectsOldLowerInterpolationEndpoint)
{
    Sync sync;
    joints(sync, 1.0, 1U);
    joints(sync, 1.3, 2U);
    imu(sync, 1.29);
    Sync::Frame frame;
    // The common time is fresh, but the motor gap cannot be interpolated safely.
    EXPECT_FALSE(sync.sample(1.31, 0.0, 0.15, frame));
}

TEST(ObservationSynchronizerTest, ReconnectionCannotMixOldAndNewMotorObjects)
{
    Sync sync;
    covered(sync);
    Sync::Frame frame;
    ASSERT_TRUE(sync.sample(1.04, 0.0, 0.15, frame));
    joints(sync, 1.05, 1U, 0.0002, 2U);
    imu(sync, 1.06);
    EXPECT_FALSE(sync.sample(1.065, frame.time, 0.15, frame));
    joints(sync, 1.07, 2U, 0.0002, 2U);
    ASSERT_TRUE(sync.sample(1.075, frame.time, 0.15, frame));
    EXPECT_EQ(frame.topology_generation, 2U);
    EXPECT_DOUBLE_EQ(frame.time, 1.06);
    EXPECT_GT(frame.oldest_source_time, 1.04);
    // A capture started before reconnect may finish after the PD producer.
    joints(sync, 1.08, 100U, 0.0, 1U);
    ASSERT_TRUE(sync.sample(1.085, 0.0, 0.15, frame));
    EXPECT_EQ(frame.topology_generation, 2U);
    EXPECT_DOUBLE_EQ(frame.time, 1.06);
}

TEST(ObservationSynchronizerTest, LateOrDuplicatePacketsCannotRewindBuffers)
{
    Sync sync;
    covered(sync);
    joints(sync, 0.99, 3U);
    joints(sync, 1.04, 1U);
    imu(sync, 0.98);
    imu(sync, 1.03);
    Sync::Frame frame;
    ASSERT_TRUE(sync.sample(1.05, 0.0, 0.15, frame));
    EXPECT_DOUBLE_EQ(frame.time, 1.02);
    EXPECT_EQ(frame.joint_sequence[0], 2U);
}

TEST(ObservationSynchronizerTest, NewPacketAtSamePositionStillAdvancesTime)
{
    Sync sync;
    Sync::Joints position{}, velocity{}, received{};
    Sync::Sequences sequence{};
    received.fill(1.0);
    sequence.fill(1U);
    sync.pushJoints(position, velocity, received, sequence, 1U);
    imu(sync, 1.0);
    Sync::Frame frame;
    ASSERT_TRUE(sync.sample(1.01, 0.0, 0.15, frame));
    received.fill(1.02);
    sequence.fill(2U);
    sync.pushJoints(position, velocity, received, sequence, 1U);
    imu(sync, 1.02);
    ASSERT_TRUE(sync.sample(1.03, frame.time, 0.15, frame));
    EXPECT_DOUBLE_EQ(frame.time, 1.02);
    EXPECT_EQ(frame.position, position);
}

TEST(ObservationSynchronizerTest, GravityRemainsUnitLengthAfterInterpolation)
{
    Sync sync;
    joints(sync, 1.01, 1U);
    sync.pushImu(1.0, {}, {0.0, 0.0, -1.0});
    sync.pushImu(1.02, {}, {0.6, 0.0, -0.8});
    Sync::Frame frame;
    ASSERT_TRUE(sync.sample(1.03, 0.0, 0.15, frame));
    EXPECT_NEAR(std::hypot(frame.projected_gravity[0], frame.projected_gravity[1],
                           frame.projected_gravity[2]), 1.0, 1.0e-12);
    EXPECT_NEAR(frame.projected_gravity[0], 0.3 / std::sqrt(0.9), 1.0e-12);
}

TEST(ObservationSynchronizerTest, InvalidImuCannotReplaceValidSamples)
{
    Sync sync;
    covered(sync);
    sync.pushImu(1.04, {std::numeric_limits<double>::quiet_NaN(), 0.0, 0.0},
                 {0.0, 0.0, -1.0});
    sync.pushImu(1.05, {}, {});
    Sync::Frame frame;
    ASSERT_TRUE(sync.sample(1.06, 0.0, 0.15, frame));
    EXPECT_DOUBLE_EQ(frame.imu_received_at, 1.03);
}

TEST(ObservationSynchronizerTest, InvalidTimeBoundsDoNotChangeOutput)
{
    Sync sync;
    covered(sync);
    Sync::Frame frame;
    frame.time = 42.0;
    EXPECT_FALSE(sync.sample(std::numeric_limits<double>::quiet_NaN(), 0.0, 0.15, frame));
    EXPECT_FALSE(sync.sample(1.04, -1.0, 0.15, frame));
    EXPECT_FALSE(sync.sample(1.04, 0.0, 0.0, frame));
    EXPECT_DOUBLE_EQ(frame.time, 42.0);
}

TEST(ObservationSynchronizerTest, LongRunningBuffersRetainRecentBrackets)
{
    Sync sync;
    for (std::uint64_t i = 1U; i <= 1000U; ++i) {
        const double time = 1.0 + i * 0.002;
        joints(sync, time, i, 0.0001);
        imu(sync, time);
    }
    Sync::Frame frame;
    ASSERT_TRUE(sync.sample(3.01, 0.0, 0.15, frame));
    EXPECT_DOUBLE_EQ(frame.time, 3.0);
    EXPECT_NEAR(frame.position[11], 17.0, 1.0e-12);
}

}  // namespace

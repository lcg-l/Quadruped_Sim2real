#include <atomic>
#include <thread>
#include <vector>

#include <gtest/gtest.h>
#include <ros/ros.h>

#include "livelybot_serial/hardware/motor.h"

namespace
{

void initializeRosForTest()
{
    if (!ros::isInitialized())
    {
        int argc = 1;
        char node_name[] = "livelybot_serial_motor_snapshot_test";
        char* argv[] = {node_name, nullptr};
        ros::init(argc, argv, node_name, ros::init_options::NoSigintHandler);
    }
}

TEST(MotorSnapshot, ReturnsAValueCopyWithAllFeedbackFields)
{
    initializeRosForTest();
    motor target(1, 1, 1, nullptr, 1);
    target.set_motor_type(mGeneral);
    target.fresh_data(0x91U, 0x04U, 1000, -200, 30);

    const motor_back_t snapshot = target.get_feedback_snapshot();
    EXPECT_EQ(0x91U, snapshot.mode);
    EXPECT_EQ(0x04U, snapshot.fault);
    EXPECT_NEAR(1000.0 * my_2pi / 10000.0, snapshot.position, 1e-6);
    EXPECT_NEAR(-200.0 * my_2pi / 4000.0, snapshot.velocity, 1e-6);
    // The test intentionally does not load a robot parameter tree; verify
    // that the snapshot carries the configured object id without assuming a
    // specific parameter value.
    EXPECT_EQ(static_cast<unsigned int>(target.get_motor_id()), snapshot.ID);
    EXPECT_GT(snapshot.time, 0.0);
}

TEST(MotorSnapshot, ReceiveSequenceAdvancesOnPacketsNotCacheReads)
{
    initializeRosForTest();
    motor target(1, 1, 1, nullptr, 1);
    target.set_motor_type(mGeneral);
    std::uint64_t sequence = 99U;
    double received = -1.0;
    target.get_feedback_snapshot(&sequence, &received);
    EXPECT_EQ(0U, sequence);
    EXPECT_DOUBLE_EQ(0.0, received);

    target.fresh_data(0x91U, 0U, 1000, 0, 0);
    const motor_back_t first = target.get_feedback_snapshot(&sequence, &received);
    ASSERT_EQ(1U, sequence);
    ASSERT_GT(received, 0.0);
    const double first_received = received;
    target.get_feedback_snapshot(&sequence, &received);
    EXPECT_EQ(1U, sequence);
    EXPECT_DOUBLE_EQ(first_received, received);

    // Identical q/dq is still a new response while the robot is standing.
    target.fresh_data(0x91U, 0U, 1000, 0, 0);
    const motor_back_t second = target.get_feedback_snapshot(&sequence, &received);
    EXPECT_EQ(2U, sequence);
    EXPECT_GE(received, first_received);
    EXPECT_FLOAT_EQ(first.position, second.position);
    EXPECT_FLOAT_EQ(first.velocity, second.velocity);
}

TEST(MotorSnapshot, SequenceAndStateAreCopiedUnderTheSameLock)
{
    initializeRosForTest();
    motor target(1, 1, 1, nullptr, 1);
    target.set_motor_type(mGeneral);
    std::atomic<bool> running{true};
    std::atomic<unsigned int> invalid{0U};
    std::thread reader([&]() {
        while (running.load())
        {
            std::uint64_t sequence = 0U;
            double received = 0.0;
            const motor_back_t state = target.get_feedback_snapshot(&sequence, &received);
            if (sequence > 0U &&
                (state.mode != static_cast<uint8_t>(sequence % 4U) || received <= 0.0))
            {
                invalid.fetch_add(1U);
            }
        }
    });
    for (std::uint64_t sequence = 1U; sequence <= 2000U; ++sequence)
    {
        target.fresh_data(static_cast<uint8_t>(sequence % 4U), 0U, 0, 0, 0);
    }
    running.store(false);
    reader.join();
    EXPECT_EQ(0U, invalid.load());
}

TEST(MotorSnapshot, ConcurrentUpdatesNeverExposePartiallyWrittenState)
{
    initializeRosForTest();
    motor target(1, 1, 1, nullptr, 1);
    target.set_motor_type(mGeneral);
    std::atomic<bool> running{true};
    std::atomic<unsigned int> invalid{0U};

    std::vector<std::thread> readers;
    for (int i = 0; i < 4; ++i)
    {
        readers.emplace_back([&]() {
            while (running.load())
            {
                const motor_back_t snapshot = target.get_feedback_snapshot();
                if (snapshot.mode > 3U || snapshot.fault > 3U ||
                    snapshot.position < -0.001F || snapshot.position > 0.7F ||
                    snapshot.velocity < -0.32F || snapshot.velocity > 0.001F ||
                    snapshot.time <= 0.0)
                {
                    invalid.fetch_add(1U);
                }
            }
        });
    }

    for (int i = 0; i < 2000; ++i)
    {
        // Each update has a unique, internally consistent tuple.  A torn
        // read would produce a value outside this deliberately narrow set.
        target.fresh_data(static_cast<uint8_t>(i % 4),
                          static_cast<uint8_t>((i / 4) % 4),
                          static_cast<int16_t>(i % 1000),
                          static_cast<int16_t>(-(i % 200)),
                          0);
    }
    running.store(false);
    for (std::thread& reader : readers)
    {
        reader.join();
    }
    EXPECT_EQ(0U, invalid.load());
}

}  // namespace

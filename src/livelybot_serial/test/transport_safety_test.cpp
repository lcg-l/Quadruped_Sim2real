#include <chrono>
#include <string>
#include <vector>

#include <gtest/gtest.h>

#include "livelybot_serial/hardware/bounded_retry.h"
#include "livelybot_serial/hardware/serial_port_binding.h"
#include "livelybot_serial/hardware/stop_command.h"

namespace
{

using livelybot_serial::hardware::SerialPortBinding;

TEST(SerialPortBinding, UsesSerialIdInsteadOfEnumerationOrder)
{
    const std::vector<SerialPortBinding> configured{
        {3, "RL", "/dev/serial/by-id/htdw-rl"},
        {1, "FL", "/dev/serial/by-id/htdw-fl"},
        {4, "RR", "/dev/serial/by-path/pci-rr"},
        {2, "FR", "/dev/serial/by-id/htdw-fr"},
    };
    std::vector<SerialPortBinding> indexed;
    std::string error;

    ASSERT_TRUE(livelybot_serial::hardware::normalizeSerialPortBindings(
        configured, 4U, indexed, error)) << error;
    ASSERT_EQ(4U, indexed.size());
    EXPECT_EQ("FL", indexed[0].role);
    EXPECT_EQ("FR", indexed[1].role);
    EXPECT_EQ("RL", indexed[2].role);
    EXPECT_EQ("RR", indexed[3].role);
}

TEST(SerialPortBinding, RejectsPrefixDiscoveryAndDuplicateIdentity)
{
    std::vector<SerialPortBinding> indexed;
    std::string error;
    EXPECT_FALSE(livelybot_serial::hardware::normalizeSerialPortBindings(
        {{1, "FL", "/dev/ttyACM"}}, 1U, indexed, error));
    EXPECT_NE(std::string::npos, error.find("explicit"));

    ASSERT_TRUE(livelybot_serial::hardware::normalizeSerialPortBindings(
        {{1, "FL", "/dev/serial/by-id/htdw-fl"},
         {2, "FR", "/dev/serial/by-id/htdw-fr"}},
        2U, indexed, error)) << error;
    EXPECT_FALSE(livelybot_serial::hardware::validateResolvedSerialTargets(
        indexed, {"/dev/ttyACM0", "/dev/ttyACM0"}, error));
    EXPECT_NE(std::string::npos, error.find("same device"));
}

TEST(StopRetry, RetriesTransientFailureAndHonorsAttemptLimit)
{
    unsigned int calls = 0U;
    unsigned int attempts_used = 0U;
    const auto deadline =
        std::chrono::steady_clock::now() + std::chrono::milliseconds(100);
    EXPECT_TRUE(livelybot_serial::hardware::boundedRetryUntil(
        4U, deadline, std::chrono::milliseconds(0),
        [&calls]() { return ++calls == 3U; }, &attempts_used));
    EXPECT_EQ(3U, calls);
    EXPECT_EQ(3U, attempts_used);

    calls = 0U;
    EXPECT_FALSE(livelybot_serial::hardware::boundedRetryUntil(
        2U, deadline, std::chrono::milliseconds(0),
        [&calls]() {
            ++calls;
            return false;
        },
        &attempts_used));
    EXPECT_EQ(2U, calls);
    EXPECT_EQ(2U, attempts_used);
}

TEST(StopProtocol, DoesNotClaimAnAcknowledgementThatDoesNotExist)
{
    EXPECT_FALSE(livelybot_serial::protocol::kStopAcknowledgementSupported);
}

}  // namespace

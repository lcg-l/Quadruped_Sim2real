#include <chrono>
#include <fcntl.h>
#include <pty.h>
#include <string>
#include <thread>
#include <unistd.h>

#include <gtest/gtest.h>
#include <ros/ros.h>

#include "livelybot_serial/hardware/stop_command.h"
#include "livelybot_serial/lively_serial.h"

namespace
{

void initializeRosForTest()
{
    if (!ros::isInitialized())
    {
        int argc = 1;
        char node_name[] = "livelybot_serial_serial_transport_test";
        char* argv[] = {node_name, nullptr};
        ros::init(argc, argv, node_name, ros::init_options::NoSigintHandler);
    }
}

class PseudoTerminal
{
public:
    PseudoTerminal()
    {
        char slave_name[128] = {};
        if (openpty(&master_fd_, &slave_fd_, slave_name, nullptr, nullptr) == 0)
        {
            slave_path_ = slave_name;
        }
    }

    ~PseudoTerminal()
    {
        if (master_fd_ >= 0) {
            ::close(master_fd_);
        }
        if (slave_fd_ >= 0) {
            ::close(slave_fd_);
        }
    }

    bool valid() const { return master_fd_ >= 0 && slave_fd_ >= 0 && !slave_path_.empty(); }
    const std::string& slavePath() const { return slave_path_; }

private:
    int master_fd_ = -1;
    int slave_fd_ = -1;
    std::string slave_path_;
};

TEST(SerialTransport, StopFrameWriteAndBoundedQueueCheck)
{
    initializeRosForTest();
    PseudoTerminal pty;
    if (!pty.valid()) {
        GTEST_SKIP() << "openpty is unavailable";
    }

    std::string port_path = pty.slavePath();
    lively_serial transport(&port_path, 115200U);
    ASSERT_TRUE(transport.is_ready());

    cdc_tr_message_s frame{};
    livelybot_serial::protocol::prepare_stop_command(frame);
    ASSERT_TRUE(transport.send_2(&frame));

    const auto begin = std::chrono::steady_clock::now();
    EXPECT_TRUE(transport.flush_output(std::chrono::milliseconds(100)));
    const auto elapsed = std::chrono::duration_cast<std::chrono::milliseconds>(
        std::chrono::steady_clock::now() - begin);
    EXPECT_LT(elapsed.count(), 500);
}

TEST(SerialTransport, FeedbackReadDoesNotStarveStopWrite)
{
    initializeRosForTest();
    PseudoTerminal pty;
    if (!pty.valid()) {
        GTEST_SKIP() << "openpty is unavailable";
    }

    std::string port_path = pty.slavePath();
    lively_serial transport(&port_path, 115200U);
    ASSERT_TRUE(transport.is_ready());

    std::thread receiver(&lively_serial::recv_1for6_42, &transport);
    std::this_thread::sleep_for(std::chrono::milliseconds(20));

    cdc_tr_message_s frame{};
    livelybot_serial::protocol::prepare_stop_command(frame);
    const auto begin = std::chrono::steady_clock::now();
    EXPECT_TRUE(transport.send_2(&frame, std::chrono::milliseconds(250)));
    const auto elapsed = std::chrono::duration_cast<std::chrono::milliseconds>(
        std::chrono::steady_clock::now() - begin);
    EXPECT_LT(elapsed.count(), 250);

    transport.set_run_flag(false);
    receiver.join();
}

TEST(SerialTransport, RejectsInvalidFramesAndNullPort)
{
    initializeRosForTest();
    PseudoTerminal pty;
    if (!pty.valid()) {
        GTEST_SKIP() << "openpty is unavailable";
    }

    std::string port_path = pty.slavePath();
    lively_serial transport(&port_path, 115200U);
    ASSERT_TRUE(transport.is_ready());
    cdc_tr_message_s invalid{};
    invalid.head.s.len = CDC_TR_MESSAGE_DATA_LEN + 1U;
    EXPECT_FALSE(transport.send_2(&invalid));
    EXPECT_FALSE(transport.send_2(nullptr));

    lively_serial null_transport(nullptr, 115200U);
    EXPECT_FALSE(null_transport.is_ready());
}

}  // namespace

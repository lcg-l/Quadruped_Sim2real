#include <gtest/gtest.h>

#include "livelybot_serial/hardware/stop_command.h"

namespace
{

TEST(StopCommand, UsesExistingBroadcastMode)
{
    cdc_tr_message_s message{};
    message.head.s.cmd = MODE_POS_VEL_TQE_KP_KD;
    message.head.s.len = CDC_TR_MESSAGE_DATA_LEN;
    message.data.data[0] = 0x00U;
    message.data.data[1] = 0xA5U;

    livelybot_serial::protocol::prepare_stop_command(message);

    EXPECT_EQ(0xF7U, message.head.s.head);
    EXPECT_EQ(MODE_STOP, message.head.s.cmd);
    EXPECT_EQ(1U, message.head.s.len);
    EXPECT_EQ(0U, message.head.s.crc8);
    EXPECT_EQ(0U, message.head.s.crc16);
    EXPECT_EQ(livelybot_serial::protocol::kBroadcastMotorId,
              message.data.data[0]);
}

TEST(StopCommand, WireLengthExcludesStalePayload)
{
    cdc_tr_message_s message{};
    message.data.data[1] = 0xA5U;

    livelybot_serial::protocol::prepare_stop_command(message);

    // send_2 serializes sizeof(header) + len bytes.  Keeping len at one is
    // the invariant that prevents bytes left by a previous command from being
    // sent as part of the stop frame.
    EXPECT_EQ(sizeof(cdc_tr_message_head_s) + 1U,
              sizeof(cdc_tr_message_head_s) + message.head.s.len);
    EXPECT_EQ(0xA5U, message.data.data[1]);
}

TEST(StopCommand, RebuildsAllSafetyHeaderFieldsFromAStaleFrame)
{
    cdc_tr_message_s message{};
    message.head.s.head = 0x12U;
    message.head.s.cmd = MODE_POS_VEL_TQE_KP_KD;
    message.head.s.len = CDC_TR_MESSAGE_DATA_LEN;
    message.head.s.crc8 = 0x34U;
    message.head.s.crc16 = 0x5678U;
    message.data.data[0] = 0x01U;

    livelybot_serial::protocol::prepare_stop_command(message);

    EXPECT_EQ(0xF7U, message.head.s.head);
    EXPECT_EQ(MODE_STOP, message.head.s.cmd);
    EXPECT_EQ(1U, message.head.s.len);
    EXPECT_EQ(0U, message.head.s.crc8);
    EXPECT_EQ(0U, message.head.s.crc16);
    EXPECT_EQ(livelybot_serial::protocol::kBroadcastMotorId,
              message.data.data[0]);
}

}  // namespace

#ifndef LIVELYBOT_SERIAL_STOP_COMMAND_H_
#define LIVELYBOT_SERIAL_STOP_COMMAND_H_

#include "../serial_struct.h"

#include <cstdint>

namespace livelybot_serial
{
namespace protocol
{

// MODE_STOP accepts the broadcast motor id on every CAN port.  The value is
// part of the existing wire protocol (it is also used by the SDK's previous
// canport::set_stop implementation), rather than a new controller mode.
constexpr std::uint8_t kBroadcastMotorId = 0x7FU;

// The documented receive modes contain no MODE_STOP response. Keep this
// capability explicit so transport completion is never mistaken for a motor
// disable acknowledgement.
constexpr bool kStopAcknowledgementSupported = false;

// Prepare exactly one stop command for the port.  The payload length is kept
// at one byte so stale bytes from a previous position command can never be
// transmitted as part of the stop frame.
inline void prepare_stop_command(cdc_tr_message_s& message) noexcept
{
    message.head.s.head = 0xF7U;
    message.head.s.cmd = MODE_STOP;
    message.head.s.len = 1U;
    message.head.s.crc8 = 0U;
    message.head.s.crc16 = 0U;
    message.data.data[0] = kBroadcastMotorId;
}

}  // namespace protocol
}  // namespace livelybot_serial

#endif  // LIVELYBOT_SERIAL_STOP_COMMAND_H_

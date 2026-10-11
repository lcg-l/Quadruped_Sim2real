#ifndef LIVELYBOT_SERIAL_STOP_COMMAND_H_
#define LIVELYBOT_SERIAL_STOP_COMMAND_H_

#include "../serial_struct.h"

#include <cstdint>

namespace livelybot_serial
{
namespace protocol
{

// MODE_STOP 在每个 CAN 端口上均接受广播电机编号。此值来自现有通信协议，旧 canport::set_stop 也使用它，不是新增控制模式。
constexpr std::uint8_t kBroadcastMotorId = 0x7FU;

// 已记录的接收模式不包含 MODE_STOP 应答。显式标明这一能力限制，避免把传输完成误认为电机失能确认。
constexpr bool kStopAcknowledgementSupported = false;

// 为端口准备一条停止命令。负载长度保持为一个字节，确保前一条位置命令留下的数据不会随停止帧发出。
inline void prepare_stop_command(cdc_tr_message_s& message) noexcept
{
    message.head.s.head = 0xF7U;
    message.head.s.cmd = MODE_STOP;
    message.head.s.len = 1U;
    message.head.s.crc8 = 0U;
    message.head.s.crc16 = 0U;
    message.data.data[0] = kBroadcastMotorId;
}

}  // 命名空间结束：protocol
}  // 命名空间结束：livelybot_serial

#endif  // 头文件保护结束：LIVELYBOT_SERIAL_STOP_COMMAND_H_。

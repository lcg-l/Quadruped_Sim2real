#ifndef LIVELYBOT_SERIAL_SERIAL_PORT_BINDING_H_
#define LIVELYBOT_SERIAL_SERIAL_PORT_BINDING_H_

#include <cstddef>
#include <string>
#include <vector>

namespace livelybot_serial
{
namespace hardware
{

// A serial_id is the explicit link between the hardware topology and one
// persistent host device name. The role is diagnostic metadata (for example,
// FL or RR); sequence order in YAML is deliberately not an identity source.
struct SerialPortBinding
{
    int serial_id = 0;
    std::string role;
    std::string path;
};

// Validate and index the explicit fallback bindings by serial_id. The primary
// reference topology uses robot/Serial_Type discovery; this helper accepts
// only persistent identities so the fallback cannot silently depend on
// /dev/ttyACM* enumeration order.
bool normalizeSerialPortBindings(
    const std::vector<SerialPortBinding>& configured,
    std::size_t expected_count,
    std::vector<SerialPortBinding>& indexed,
    std::string& error);

// Reject two configured identities that currently resolve to the same device.
// Keeping this separate makes the ambiguity rule testable without hardware;
// the caller remains responsible for realpath/stat before invoking it.
bool validateResolvedSerialTargets(
    const std::vector<SerialPortBinding>& indexed,
    const std::vector<std::string>& resolved_targets,
    std::string& error);

}  // namespace hardware
}  // namespace livelybot_serial

#endif  // LIVELYBOT_SERIAL_SERIAL_PORT_BINDING_H_

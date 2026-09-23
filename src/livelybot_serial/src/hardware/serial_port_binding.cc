#include "livelybot_serial/hardware/serial_port_binding.h"

#include <algorithm>
#include <set>

namespace livelybot_serial
{
namespace hardware
{
namespace
{

bool startsWith(const std::string& value, const char* prefix)
{
    return value.compare(0U, std::char_traits<char>::length(prefix), prefix) == 0;
}

bool isPersistentSerialPath(const std::string& path)
{
    if (!startsWith(path, "/dev/serial/by-id/") &&
        !startsWith(path, "/dev/serial/by-path/"))
    {
        return false;
    }

    const std::size_t separator = path.find_last_of('/');
    return separator != std::string::npos && separator + 1U < path.size() &&
           path.find("..") == std::string::npos &&
           path.find_first_of("*?[") == std::string::npos;
}

}  // namespace

bool normalizeSerialPortBindings(
    const std::vector<SerialPortBinding>& configured,
    const std::size_t expected_count,
    std::vector<SerialPortBinding>& indexed,
    std::string& error)
{
    indexed.clear();
    error.clear();
    if (expected_count == 0U)
    {
        error = "configured CAN topology has no serial ports";
        return false;
    }
    if (configured.size() != expected_count)
    {
        error = "Serial_Ports count does not match configured CAN port count";
        return false;
    }

    std::set<int> ids;
    std::set<std::string> roles;
    std::set<std::string> paths;
    for (const SerialPortBinding& binding : configured)
    {
        if (binding.serial_id < 1 ||
            static_cast<std::size_t>(binding.serial_id) > expected_count)
        {
            error = "Serial_Ports contains an out-of-range serial_id";
            return false;
        }
        if (binding.role.empty())
        {
            error = "Serial_Ports contains an empty role";
            return false;
        }
        if (!isPersistentSerialPath(binding.path))
        {
            error = "serial path for role " + binding.role +
                    " must be an explicit /dev/serial/by-id or by-path entry";
            return false;
        }
        if (!ids.insert(binding.serial_id).second)
        {
            error = "Serial_Ports contains a duplicate serial_id";
            return false;
        }
        if (!roles.insert(binding.role).second)
        {
            error = "Serial_Ports contains a duplicate role";
            return false;
        }
        if (!paths.insert(binding.path).second)
        {
            error = "Serial_Ports contains a duplicate persistent path";
            return false;
        }
    }

    indexed.resize(expected_count);
    for (const SerialPortBinding& binding : configured)
    {
        indexed[static_cast<std::size_t>(binding.serial_id - 1)] = binding;
    }
    return true;
}

bool validateResolvedSerialTargets(
    const std::vector<SerialPortBinding>& indexed,
    const std::vector<std::string>& resolved_targets,
    std::string& error)
{
    error.clear();
    if (indexed.empty() || indexed.size() != resolved_targets.size())
    {
        error = "resolved serial target count does not match Serial_Ports";
        return false;
    }

    std::set<std::string> unique_targets;
    for (std::size_t index = 0U; index < resolved_targets.size(); ++index)
    {
        if (resolved_targets[index].empty())
        {
            error = "persistent serial path for role " + indexed[index].role +
                    " did not resolve";
            return false;
        }
        if (!unique_targets.insert(resolved_targets[index]).second)
        {
            error = "multiple Serial_Ports entries resolve to the same device";
            return false;
        }
    }
    return true;
}

}  // namespace hardware
}  // namespace livelybot_serial

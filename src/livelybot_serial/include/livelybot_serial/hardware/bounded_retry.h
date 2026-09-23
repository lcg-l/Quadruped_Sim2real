#ifndef LIVELYBOT_SERIAL_BOUNDED_RETRY_H_
#define LIVELYBOT_SERIAL_BOUNDED_RETRY_H_

#include <chrono>
#include <thread>

namespace livelybot_serial
{
namespace hardware
{

// Retry a small, non-blocking operation without allocating. The operation
// itself must also be bounded; this helper bounds contention/retry between
// attempts and is shared by the emergency-stop lock path and its tests.
template <typename Operation>
bool boundedRetryUntil(
    const unsigned int max_attempts,
    const std::chrono::steady_clock::time_point deadline,
    const std::chrono::milliseconds backoff,
    Operation&& operation,
    unsigned int* attempts_used = nullptr)
{
    unsigned int attempts = 0U;
    while (attempts < max_attempts &&
           std::chrono::steady_clock::now() < deadline)
    {
        ++attempts;
        if (operation())
        {
            if (attempts_used != nullptr)
            {
                *attempts_used = attempts;
            }
            return true;
        }
        if (backoff.count() > 0 &&
            std::chrono::steady_clock::now() < deadline)
        {
            std::this_thread::sleep_for(backoff);
        }
    }
    if (attempts_used != nullptr)
    {
        *attempts_used = attempts;
    }
    return false;
}

}  // namespace hardware
}  // namespace livelybot_serial

#endif  // LIVELYBOT_SERIAL_BOUNDED_RETRY_H_

#ifndef LIVELYBOT_SERIAL_BOUNDED_RETRY_H_
#define LIVELYBOT_SERIAL_BOUNDED_RETRY_H_

#include <chrono>
#include <thread>

namespace livelybot_serial
{
namespace hardware
{

// 不分配内存地重试一个短小的非阻塞操作。操作本身也必须有时间界限；此工具限制各次尝试之间的竞争与重试，供紧急停止锁路径及其测试共用。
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

}  // 命名空间结束：hardware
}  // 命名空间结束：livelybot_serial

#endif  // 头文件保护结束：LIVELYBOT_SERIAL_BOUNDED_RETRY_H_。

#ifndef QUADRUPED_POLICY_OBSERVATION_HISTORY_H_
#define QUADRUPED_POLICY_OBSERVATION_HISTORY_H_

#include <array>
#include <cstddef>

#include "quadruped_policy/policy_profile.h"
#include "quadruped_policy/policy_types.h"

namespace quadruped_policy
{

// 策略输入历史。内部索引零始终为最新帧；长度和导出顺序由 PolicyProfile 决定。
class ObservationHistory
{
public:
    explicit ObservationHistory(std::size_t history_length = 6U);

    void reset(const ObservationFrame& first_frame) noexcept;
    void clear() noexcept;

    // 首次 reset 前的 push 按 reset 处理，在稳健启动的同时保留首帧复制语义。
    void push(const ObservationFrame& frame) noexcept;

    bool initialized() const noexcept { return initialized_; }

    PolicyInput flatten(HistoryOrder order) const;
    PolicyInput currentFirst() const;
    PolicyInput oldestFirst() const;

    std::vector<ObservationFrame> framesCurrentFirst() const;

private:
    std::vector<ObservationFrame> frames_;
    bool initialized_{false};
};

}  // 命名空间结束：quadruped_policy

#endif  // 头文件保护结束：QUADRUPED_POLICY_OBSERVATION_HISTORY_H_。

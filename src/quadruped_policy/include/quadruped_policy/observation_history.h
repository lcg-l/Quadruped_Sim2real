#ifndef QUADRUPED_POLICY_OBSERVATION_HISTORY_H_
#define QUADRUPED_POLICY_OBSERVATION_HISTORY_H_

#include <array>
#include <cstddef>
#include <vector>

#include "quadruped_policy/policy_profile.h"
#include "quadruped_policy/policy_types.h"

namespace quadruped_policy
{

// 策略输入历史。内部索引零始终为最新帧；长度和导出顺序由 PolicyProfile 决定。
class ObservationHistory
{
public:
    explicit ObservationHistory(std::size_t history_length = 5U);

    void reset(const ObservationFrame& first_frame) noexcept;
    void clear() noexcept;

    // 首次 reset 前的 push 按 reset 处理，在稳健启动的同时保留首帧复制语义。
    void push(const ObservationFrame& frame) noexcept;

    bool initialized() const noexcept { return initialized_; }

    PolicyInput flatten(HistoryOrder order) const;
    PolicyInput oldestFirst() const;

    std::vector<ObservationFrame> framesCurrentFirst() const;

private:
    std::vector<ObservationFrame> frames_;
    bool initialized_{false};
};

/**
 * @brief\t维护包含返回进度的姿态策略 48 维观测历史
 * @details\t内部索引零保存最新帧，导出时按训练合同输出 oldest-first 帧序列。
 */
class PostureObservationHistory
{
public:
    /**
     * @brief\t创建固定长度的姿态策略观测历史
     * @param[in]\thistory_length 历史帧数量
     * @return\tnone
     */
    explicit PostureObservationHistory(std::size_t history_length = 5U);

    /**
     * @brief\t清空历史并移除初始化状态
     * @return\tnone
     */
    void clear() noexcept;

    /**
     * @brief\t压入一帧姿态策略观测
     * @param[in]\tframe 48 维观测帧
     * @details\t首次调用会复制当前帧填满全部历史，保持模型导出的 history_reset 合同。
     * @return\tnone
     */
    void push(const PostureObservationFrame& frame) noexcept;

    /**
     * @brief\t按指定历史顺序展平观测
     * @param[in]\torder 历史帧导出顺序
     * @return\t展平后的策略输入
     */
    PolicyInput flatten(HistoryOrder order) const;

private:
    std::vector<PostureObservationFrame> frames_;
    bool initialized_{false};
};

}  // 命名空间结束：quadruped_policy

#endif  // 头文件保护结束：QUADRUPED_POLICY_OBSERVATION_HISTORY_H_。

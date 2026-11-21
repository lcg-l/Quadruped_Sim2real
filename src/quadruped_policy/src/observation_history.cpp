#include "quadruped_policy/observation_history.h"

#include <algorithm>
#include <stdexcept>

namespace quadruped_policy
{

ObservationHistory::ObservationHistory(const std::size_t history_length)
    : frames_(history_length)
{
    if (history_length == 0U) {
        throw std::invalid_argument("observation history length must be positive");
    }
}

void ObservationHistory::reset(const ObservationFrame& first_frame) noexcept
{
    std::fill(frames_.begin(), frames_.end(), first_frame);
    initialized_ = true;
}

void ObservationHistory::clear() noexcept
{
    for (auto& frame : frames_) {
        frame.fill(0.0F);
    }
    initialized_ = false;
}

void ObservationHistory::push(const ObservationFrame& frame) noexcept
{
    if (!initialized_) {
        reset(frame);
        return;
    }

    for (std::size_t i = frames_.size() - 1U; i > 0U; --i) {
        frames_[i] = frames_[i - 1];
    }
    frames_[0] = frame;
}

PolicyInput ObservationHistory::flatten(const HistoryOrder order) const
{
    if (!initialized_) {
        throw std::logic_error("observation history has not been initialized");
    }

    PolicyInput result{};
    result.reserve(frames_.size() * kSingleObservationSize);
    if (order == HistoryOrder::FrameMajorCurrentFirst) {
        for (const auto& frame : frames_) {
            result.insert(result.end(), frame.begin(), frame.end());
        }
    } else if (order == HistoryOrder::FrameMajorOldestFirst) {
        for (auto frame = frames_.crbegin(); frame != frames_.crend(); ++frame) {
            result.insert(result.end(), frame->begin(), frame->end());
        }
    } else {
        throw std::invalid_argument("unknown observation history order");
    }
    return result;
}

PolicyInput ObservationHistory::currentFirst() const
{
    return flatten(HistoryOrder::FrameMajorCurrentFirst);
}

PolicyInput ObservationHistory::oldestFirst() const
{
    return flatten(HistoryOrder::FrameMajorOldestFirst);
}

std::vector<ObservationFrame>
ObservationHistory::framesCurrentFirst() const
{
    if (!initialized_) {
        throw std::logic_error("observation history has not been initialized");
    }
    return frames_;
}

}  // 命名空间结束：quadruped_policy

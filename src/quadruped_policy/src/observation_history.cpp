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
    if (order == HistoryOrder::FrameMajorOldestFirst) {
        for (auto frame = frames_.crbegin(); frame != frames_.crend(); ++frame) {
            result.insert(result.end(), frame->begin(), frame->end());
        }
    } else {
        throw std::invalid_argument("unknown observation history order");
    }
    return result;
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

PostureObservationHistory::PostureObservationHistory(
    const std::size_t history_length)
    : frames_(history_length)
{
    if (history_length == 0U) {
        throw std::invalid_argument(
            "posture observation history length must be positive");
    }
}

void PostureObservationHistory::clear() noexcept
{
    for (auto& frame : frames_) {
        frame.fill(0.0F);
    }
    initialized_ = false;
}

void PostureObservationHistory::push(
    const PostureObservationFrame& frame) noexcept
{
    if (!initialized_) {
        std::fill(frames_.begin(), frames_.end(), frame);
        initialized_ = true;
        return;
    }
    for (std::size_t i = frames_.size() - 1U; i > 0U; --i) {
        frames_[i] = frames_[i - 1U];
    }
    frames_[0] = frame;
}

PolicyInput PostureObservationHistory::flatten(
    const HistoryOrder order) const
{
    if (!initialized_) {
        throw std::logic_error(
            "posture observation history has not been initialized");
    }
    if (order != HistoryOrder::FrameMajorOldestFirst) {
        throw std::invalid_argument("unknown posture observation history order");
    }
    PolicyInput result{};
    result.reserve(frames_.size() * kPostureObservationSize);
    for (auto frame = frames_.crbegin(); frame != frames_.crend(); ++frame) {
        result.insert(result.end(), frame->begin(), frame->end());
    }
    return result;
}

}  // 命名空间结束：quadruped_policy

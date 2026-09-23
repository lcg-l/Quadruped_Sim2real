#include "quadruped_policy/observation_history.h"

#include <algorithm>
#include <stdexcept>

namespace quadruped_policy
{

void ObservationHistory::reset(const ObservationFrame& first_frame) noexcept
{
    frames_.fill(first_frame);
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

    for (std::size_t i = kHistoryLength - 1; i > 0; --i) {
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
    auto destination = result.begin();
    if (order == HistoryOrder::FrameMajorCurrentFirst) {
        for (const auto& frame : frames_) {
            destination = std::copy(frame.begin(), frame.end(), destination);
        }
    } else if (order == HistoryOrder::FrameMajorOldestFirst) {
        for (auto frame = frames_.crbegin(); frame != frames_.crend(); ++frame) {
            destination = std::copy(frame->begin(), frame->end(), destination);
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

std::array<ObservationFrame, kHistoryLength>
ObservationHistory::framesCurrentFirst() const
{
    if (!initialized_) {
        throw std::logic_error("observation history has not been initialized");
    }
    return frames_;
}

}  // namespace quadruped_policy

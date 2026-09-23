#include "quadruped_fsm/pose_interpolator.h"

#include <algorithm>
#include <cmath>

namespace quadruped_fsm
{

bool PoseInterpolator::finitePose(const JointArray& pose) noexcept
{
    for (const double value : pose) {
        if (!std::isfinite(value)) {
            return false;
        }
    }
    return true;
}

bool PoseInterpolator::start(const JointArray& from,
                             const JointArray& to,
                             const double duration_sec) noexcept
{
    if (!finitePose(from) || !finitePose(to) || !std::isfinite(duration_sec) || duration_sec < 0.0) {
        return false;
    }

    from_ = from;
    to_ = to;
    duration_sec_ = duration_sec;
    active_ = true;
    return true;
}

JointArray PoseInterpolator::sample(const double elapsed_sec) const noexcept
{
    if (!active_) {
        return to_;
    }

    if (duration_sec_ <= 0.0) {
        return to_;
    }
    if (!std::isfinite(elapsed_sec) || elapsed_sec <= 0.0) {
        return from_;
    }
    if (elapsed_sec >= duration_sec_) {
        return to_;
    }

    const double normalized = std::max(0.0, std::min(1.0, elapsed_sec / duration_sec_));
    // Cubic smoothstep has zero first derivative at both endpoints.
    const double blend = normalized * normalized * (3.0 - 2.0 * normalized);
    JointArray result{};
    for (std::size_t index = 0U; index < kNumJoints; ++index) {
        result[index] = from_[index] + (to_[index] - from_[index]) * blend;
    }
    return result;
}

bool PoseInterpolator::finished(const double elapsed_sec) const noexcept
{
    if (!active_) {
        return true;
    }
    return duration_sec_ <= 0.0 || (std::isfinite(elapsed_sec) && elapsed_sec >= duration_sec_);
}

}  // namespace quadruped_fsm

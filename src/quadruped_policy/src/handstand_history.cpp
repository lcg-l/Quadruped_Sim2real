#include "quadruped_policy/handstand_history.h"

#include <algorithm>
#include <cmath>

namespace quadruped_policy
{

void HandstandHistory::clear() noexcept
{
    step_ = 0U;
}

const PolicyInput& HandstandHistory::push(const ObservationInput& input,
                                         const JointArray& default_position) noexcept
{
    std::array<float, kHandstandFrameSize> frame{};
    std::copy(input.base_angular_velocity.begin(), input.base_angular_velocity.end(), frame.begin());
    std::copy(input.projected_gravity.begin(), input.projected_gravity.end(), frame.begin() + 3);
    constexpr float forward_limit = 0.4F;
    constexpr float forward_deadzone = 0.1F;
    constexpr float yaw_limit = 0.5F;
    const float forward = std::clamp(input.command[0], -forward_limit, forward_limit);
    frame[6] = std::abs(forward) > forward_deadzone ? forward : 0.0F;
    frame[7] = 0.0F;
    frame[8] = std::clamp(input.command[2], -yaw_limit, yaw_limit);
    constexpr double two_pi = 6.28318530717958647692;
    constexpr unsigned period_steps = kHandstandPolicyHz * kHandstandPhasePeriodSeconds;
    constexpr std::array<double, 4> offsets{0.0, 0.5, 0.5, 0.0};
    const double phase = static_cast<double>(step_ % period_steps) / period_steps;
    for (std::size_t leg = 0U; leg < offsets.size(); ++leg) {
        const double angle = two_pi * (phase + offsets[leg]);
        frame[9 + leg] = static_cast<float>(std::sin(angle));
        frame[13 + leg] = static_cast<float>(std::cos(angle));
    }
    for (std::size_t joint = 0U; joint < kNumJoints; ++joint) {
        frame[17 + joint] = input.joint_position[joint] - default_position[joint];
        frame[29 + joint] = input.joint_velocity[joint];
        frame[41 + joint] = input.last_action[joint];
    }
    if (step_ == 0U) {
        for (std::size_t offset = 0U; offset < history_.size(); offset += frame.size()) {
            std::copy(frame.begin(), frame.end(), history_.begin() + offset);
        }
    } else {
        std::copy_backward(history_.begin(), history_.end() - frame.size(), history_.end());
        std::copy(frame.begin(), frame.end(), history_.begin());
    }
    ++step_;
    return history_;
}

}  // namespace quadruped_policy

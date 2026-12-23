#include "quadruped_deploy/command_limiter.h"

#include <algorithm>
#include <cmath>

namespace quadruped_deploy
{
namespace
{

void setError(std::string* error, const std::string& value)
{
    if (error != nullptr) {
        *error = value;
    }
}

}  // 命名空间结束。

bool poseWithinJointLimits(const CommandJointArray& pose,
                           const CommandJointArray& joint_lower,
                           const CommandJointArray& joint_upper,
                           std::string* error) noexcept
{
    if (error != nullptr) {
        error->clear();
    }
    for (std::size_t i = 0U; i < kCommandJointCount; ++i) {
        if (!std::isfinite(pose[i]) || !std::isfinite(joint_lower[i]) ||
            !std::isfinite(joint_upper[i]) ||
            joint_lower[i] > joint_upper[i] || pose[i] < joint_lower[i] ||
            pose[i] > joint_upper[i]) {
            setError(error, "pose violates joint limits at index " +
                                std::to_string(i));
            return false;
        }
    }
    return true;
}

bool gainsWithinLimits(const CommandJointArray& kp,
                       const CommandJointArray& kd,
                       const double max_kp,
                       const double max_kd,
                       std::string* error) noexcept
{
    if (error != nullptr) {
        error->clear();
    }
    if (!std::isfinite(max_kp) || !std::isfinite(max_kd) || max_kp <= 0.0 ||
        max_kd <= 0.0) {
        setError(error, "gain ceilings must be finite and positive");
        return false;
    }
    for (std::size_t i = 0U; i < kCommandJointCount; ++i) {
        if (!std::isfinite(kp[i]) || !std::isfinite(kd[i]) || kp[i] < 0.0 ||
            kd[i] < 0.0 || kp[i] > max_kp || kd[i] > max_kd) {
            setError(error, "gain violates configured ceiling at index " +
                                std::to_string(i));
            return false;
        }
    }
    return true;
}

bool limitPolicyCommand(const CommandAction& raw_action,
                        const CommandAction& previous_action,
                        const CommandJointArray& previous_target,
                        const CommandJointArray& default_position,
                        const CommandJointArray& action_scale,
                        const PolicyCommandLimits& limits,
                        CommandAction& limited_action,
                        CommandJointArray& limited_target,
                        std::string* error) noexcept
{
    if (error != nullptr) {
        error->clear();
    }
    if (!std::isfinite(limits.policy_period_seconds) ||
        limits.policy_period_seconds <= 0.0 ||
        !std::isfinite(limits.joint_limit_margin_rad) ||
        limits.joint_limit_margin_rad < 0.0) {
        setError(error, "invalid policy command limiter configuration");
        return false;
    }
    if (!limits.reference_project_compatibility &&
        (!std::isfinite(limits.max_action_magnitude) ||
         limits.max_action_magnitude <= 0.0 ||
         !std::isfinite(limits.max_action_rate_per_second) ||
         limits.max_action_rate_per_second <= 0.0 ||
         !std::isfinite(limits.max_target_rate_rad_per_second) ||
         limits.max_target_rate_rad_per_second <= 0.0)) {
        setError(error, "invalid policy command limiter configuration");
        return false;
    }

    const double action_delta = limits.max_action_rate_per_second *
                                limits.policy_period_seconds;
    const double target_delta = limits.max_target_rate_rad_per_second *
                                limits.policy_period_seconds;
    for (std::size_t i = 0U; i < kCommandJointCount; ++i) {
        const double lower = limits.reference_project_compatibility
                                 ? limits.joint_lower[i]
                                 : limits.joint_lower[i] + limits.joint_limit_margin_rad;
        const double upper = limits.reference_project_compatibility
                                 ? limits.joint_upper[i]
                                 : limits.joint_upper[i] - limits.joint_limit_margin_rad;
        const double raw = static_cast<double>(raw_action[i]);
        const double previous = static_cast<double>(previous_action[i]);
        if (!std::isfinite(raw) || !std::isfinite(previous) ||
            !std::isfinite(previous_target[i]) ||
            !std::isfinite(default_position[i]) ||
            !std::isfinite(action_scale[i]) ||
            std::abs(action_scale[i]) < 1.0e-9 || !std::isfinite(lower) ||
            !std::isfinite(upper) || lower > upper ||
            previous_target[i] < limits.joint_lower[i] ||
            previous_target[i] > limits.joint_upper[i]) {
            setError(error, "invalid policy command input at index " +
                                std::to_string(i));
            return false;
        }

        const double action_limited = limits.reference_project_compatibility
                                          ? raw
                                          : std::clamp(
                                                std::clamp(raw,
                                                           -limits.max_action_magnitude,
                                                           limits.max_action_magnitude),
                                                previous - action_delta,
                                                previous + action_delta);
        const double desired_target = default_position[i] +
                                      action_limited * action_scale[i];
        const double rate_limited_target = limits.reference_project_compatibility
                                               ? desired_target
                                               : std::clamp(
                                                     desired_target,
                                                     previous_target[i] - target_delta,
                                                     previous_target[i] + target_delta);
        limited_target[i] = std::clamp(rate_limited_target, lower, upper);
        limited_action[i] = limits.reference_project_compatibility
                                ? static_cast<float>(raw)
                                : static_cast<float>(
                                      (limited_target[i] - default_position[i]) /
                                      action_scale[i]);
        if (!std::isfinite(static_cast<double>(limited_action[i]))) {
            setError(error, "non-finite limited command at index " +
                                std::to_string(i));
            return false;
        }
    }
    return true;
}

bool buildUnclippedPolicyCommand(const CommandAction& raw_action,
                                 const CommandJointArray& default_position,
                                 const CommandJointArray& action_scale,
                                 CommandAction& action,
                                 CommandJointArray& target,
                                 std::string* error) noexcept
{
    if (error != nullptr) {
        error->clear();
    }
    for (std::size_t i = 0U; i < kCommandJointCount; ++i) {
        const double raw = static_cast<double>(raw_action[i]);
        if (!std::isfinite(raw) || !std::isfinite(default_position[i]) ||
            !std::isfinite(action_scale[i])) {
            setError(error, "invalid unclipped policy command input at index " +
                                std::to_string(i));
            return false;
        }
        const double raw_target = default_position[i] + raw * action_scale[i];
        if (!std::isfinite(raw_target)) {
            setError(error, "non-finite unclipped policy target at index " +
                                std::to_string(i));
            return false;
        }
        action[i] = raw_action[i];
        target[i] = raw_target;
    }
    return true;
}

}  // 命名空间结束：quadruped_deploy

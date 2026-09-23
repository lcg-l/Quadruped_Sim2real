#ifndef QUADRUPED_DEPLOY_COMMAND_LIMITER_H_
#define QUADRUPED_DEPLOY_COMMAND_LIMITER_H_

#include <array>
#include <cstddef>
#include <string>

namespace quadruped_deploy
{

constexpr std::size_t kCommandJointCount = 12U;
using CommandAction = std::array<float, kCommandJointCount>;
using CommandJointArray = std::array<double, kCommandJointCount>;

struct PolicyCommandLimits
{
    double policy_period_seconds{0.02};
    double max_action_magnitude{2.0};
    double max_action_rate_per_second{10.0};
    double max_target_rate_rad_per_second{4.0};
    double joint_limit_margin_rad{0.02};
    bool reference_project_compatibility{false};
    CommandJointArray joint_lower{};
    CommandJointArray joint_upper{};
};

// Rate limits a policy command in the policy action domain and again in the
// physical joint domain.  limited_action is reconstructed from the target
// that will actually be sent, so the next observation retains the training
// contract for last_action.
bool limitPolicyCommand(const CommandAction& raw_action,
                        const CommandAction& previous_action,
                        const CommandJointArray& previous_target,
                        const CommandJointArray& default_position,
                        const CommandJointArray& action_scale,
                        const PolicyCommandLimits& limits,
                        CommandAction& limited_action,
                        CommandJointArray& limited_target,
                        std::string* error = nullptr) noexcept;

bool poseWithinJointLimits(const CommandJointArray& pose,
                           const CommandJointArray& joint_lower,
                           const CommandJointArray& joint_upper,
                           std::string* error = nullptr) noexcept;

bool gainsWithinLimits(const CommandJointArray& kp,
                       const CommandJointArray& kd,
                       double max_kp,
                       double max_kd,
                       std::string* error = nullptr) noexcept;

}  // namespace quadruped_deploy

#endif  // QUADRUPED_DEPLOY_COMMAND_LIMITER_H_

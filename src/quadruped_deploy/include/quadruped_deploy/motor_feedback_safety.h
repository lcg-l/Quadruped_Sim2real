#ifndef QUADRUPED_DEPLOY_MOTOR_FEEDBACK_SAFETY_H_
#define QUADRUPED_DEPLOY_MOTOR_FEEDBACK_SAFETY_H_

#include <array>
#include <cstdint>
#include <string>

namespace quadruped_deploy
{

bool motorFeedbackStatusHealthy(
    std::uint8_t mode,
    std::uint8_t fault,
    int position_limit,
    int torque_limit,
    bool mode_contract_verified,
    const std::array<bool, 256U>& allowed_modes,
    std::string* error = nullptr,
    bool reference_project_compatibility = false) noexcept;

}  // namespace quadruped_deploy

#endif  // QUADRUPED_DEPLOY_MOTOR_FEEDBACK_SAFETY_H_

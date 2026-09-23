#include "quadruped_deploy/motor_feedback_safety.h"

namespace quadruped_deploy
{

bool motorFeedbackStatusHealthy(
    const std::uint8_t mode,
    const std::uint8_t fault,
    const int position_limit,
    const int torque_limit,
    const bool mode_contract_verified,
    const std::array<bool, 256U>& allowed_modes,
    std::string* error,
    const bool reference_project_compatibility) noexcept
{
    if (error != nullptr) {
        error->clear();
    }
    if (!reference_project_compatibility && !mode_contract_verified) {
        if (error != nullptr) {
            *error = "motor feedback mode contract is not verified";
        }
        return false;
    }
    if (!reference_project_compatibility && !allowed_modes[mode]) {
        if (error != nullptr) {
            *error = "motor reported disallowed mode " + std::to_string(mode);
        }
        return false;
    }
    if (fault != 0U) {
        if (error != nullptr) {
            *error = "motor reported fault code " + std::to_string(fault);
        }
        return false;
    }
    if (position_limit != 0 || torque_limit != 0) {
        if (error != nullptr) {
            *error = "motor SDK limit latch is active";
        }
        return false;
    }
    return true;
}

}  // namespace quadruped_deploy

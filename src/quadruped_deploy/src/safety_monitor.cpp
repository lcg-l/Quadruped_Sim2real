#include "quadruped_deploy/safety_monitor.h"

#include <cmath>

namespace quadruped_deploy
{

bool SafetyMonitor::imuHealthy(
    const double now_seconds,
    const double updated_seconds,
    const std::array<double, 3>& angular_velocity,
    const std::array<double, 3>& projected_gravity,
    std::string* error) const
{
    if (error != nullptr) {
        error->clear();
    }
    if (!std::isfinite(now_seconds) || !std::isfinite(updated_seconds) ||
        updated_seconds <= 0.0 || now_seconds - updated_seconds < -0.05 ||
        now_seconds - updated_seconds > config_.imu_timeout_seconds) {
        if (error != nullptr) {
            *error = "IMU timestamp is missing or stale";
        }
        return false;
    }

    double gravity_norm_squared = 0.0;
    for (std::size_t i = 0U; i < angular_velocity.size(); ++i) {
        if (!std::isfinite(angular_velocity[i]) ||
            !std::isfinite(projected_gravity[i])) {
            if (error != nullptr) {
                *error = "IMU contains a non-finite value";
            }
            return false;
        }
        gravity_norm_squared += projected_gravity[i] * projected_gravity[i];
    }
    const double gravity_norm = std::sqrt(gravity_norm_squared);
    if (!std::isfinite(gravity_norm) ||
        gravity_norm < config_.gravity_min_norm ||
        gravity_norm > config_.gravity_max_norm) {
        if (error != nullptr) {
            *error = "projected gravity norm is outside the safety range";
        }
        return false;
    }
    return true;
}

}  // namespace quadruped_deploy

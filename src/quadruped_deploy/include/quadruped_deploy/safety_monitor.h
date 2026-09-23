#ifndef QUADRUPED_DEPLOY_SAFETY_MONITOR_H_
#define QUADRUPED_DEPLOY_SAFETY_MONITOR_H_

#include <array>
#include <string>

namespace quadruped_deploy
{

struct SafetyMonitorConfig
{
    double imu_timeout_seconds{0.20};
    double gravity_min_norm{0.80};
    double gravity_max_norm{1.20};
};

// Sensor-only checks live here so the ROS callbacks and the control loops use
// exactly the same finite-value and freshness rules.  The class has no ROS or
// hardware dependency and is consequently usable in host-side tests.
class SafetyMonitor
{
public:
    explicit SafetyMonitor(const SafetyMonitorConfig& config = SafetyMonitorConfig{})
        : config_(config)
    {
    }

    bool imuHealthy(double now_seconds,
                   double updated_seconds,
                   const std::array<double, 3>& angular_velocity,
                   const std::array<double, 3>& projected_gravity,
                   std::string* error = nullptr) const;

private:
    SafetyMonitorConfig config_{};
};

}  // namespace quadruped_deploy

#endif  // QUADRUPED_DEPLOY_SAFETY_MONITOR_H_

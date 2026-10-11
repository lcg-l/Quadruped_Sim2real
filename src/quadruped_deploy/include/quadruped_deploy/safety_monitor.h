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

// 传感器检查集中在此，使 ROS 回调与控制循环使用完全一致的有限值和新鲜度规则。此类不依赖 ROS 或硬件，可用于主机侧测试。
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

}  // 命名空间结束：quadruped_deploy

#endif  // 头文件保护结束：QUADRUPED_DEPLOY_SAFETY_MONITOR_H_。

#include <gtest/gtest.h>

#include <array>
#include <cmath>
#include <limits>
#include <string>

#include "quadruped_deploy/safety_monitor.h"

namespace
{

TEST(SafetyMonitorTest, AcceptsFreshUnitGravity)
{
    quadruped_deploy::SafetyMonitor monitor;
    const std::array<double, 3> angular_velocity{{0.0, 0.0, 0.0}};
    const std::array<double, 3> gravity{{0.0, 0.0, -1.0}};
    EXPECT_TRUE(monitor.imuHealthy(10.0, 9.95, angular_velocity, gravity));
}

TEST(SafetyMonitorTest, RejectsStaleOrInvalidGravity)
{
    quadruped_deploy::SafetyMonitor monitor;
    const std::array<double, 3> angular_velocity{{0.0, 0.0, 0.0}};
    const std::array<double, 3> gravity{{0.0, 0.0, -1.0}};
    EXPECT_FALSE(monitor.imuHealthy(10.0, 9.0, angular_velocity, gravity));

    const std::array<double, 3> invalid_gravity{{0.0, 0.0, 0.0}};
    EXPECT_FALSE(monitor.imuHealthy(10.0, 9.95, angular_velocity,
                                    invalid_gravity));
}

TEST(SafetyMonitorTest, RejectsNonFiniteValuesAndTimestamps)
{
    quadruped_deploy::SafetyMonitor monitor;
    const std::array<double, 3> valid_gravity{{0.0, 0.0, -1.0}};
    const std::array<double, 3> valid_angular_velocity{{0.0, 0.0, 0.0}};
    std::string error;

    auto angular_velocity = valid_angular_velocity;
    angular_velocity[1] = std::numeric_limits<double>::quiet_NaN();
    EXPECT_FALSE(monitor.imuHealthy(10.0, 9.95, angular_velocity,
                                    valid_gravity, &error));
    EXPECT_NE(error.find("non-finite"), std::string::npos);

    auto gravity = valid_gravity;
    gravity[0] = std::numeric_limits<double>::infinity();
    EXPECT_FALSE(monitor.imuHealthy(10.0, 9.95, valid_angular_velocity,
                                    gravity, &error));
    EXPECT_NE(error.find("non-finite"), std::string::npos);

    EXPECT_FALSE(monitor.imuHealthy(std::numeric_limits<double>::quiet_NaN(),
                                    9.95, valid_angular_velocity,
                                    valid_gravity, &error));
    EXPECT_FALSE(monitor.imuHealthy(10.0, 0.0, valid_angular_velocity,
                                    valid_gravity, &error));
}

TEST(SafetyMonitorTest, AcceptsConfiguredGravityNormBoundaries)
{
    quadruped_deploy::SafetyMonitorConfig config{};
    config.imu_timeout_seconds = 1.0;
    config.gravity_min_norm = 0.5;
    config.gravity_max_norm = 1.5;
    quadruped_deploy::SafetyMonitor monitor(config);
    const std::array<double, 3> angular_velocity{{0.0, 0.0, 0.0}};

    EXPECT_TRUE(monitor.imuHealthy(
        10.0, 9.0, angular_velocity, std::array<double, 3>{{0.0, 0.0, -0.5}}));
    EXPECT_TRUE(monitor.imuHealthy(
        10.0, 9.0, angular_velocity, std::array<double, 3>{{0.0, 0.0, -1.5}}));
    EXPECT_FALSE(monitor.imuHealthy(
        10.0, 9.0, angular_velocity, std::array<double, 3>{{0.0, 0.0, -0.49}}));
    EXPECT_FALSE(monitor.imuHealthy(
        10.0, 9.0, angular_velocity, std::array<double, 3>{{0.0, 0.0, -1.51}}));
}

}  // namespace

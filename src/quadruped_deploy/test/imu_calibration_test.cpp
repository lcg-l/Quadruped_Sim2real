#include "quadruped_deploy/imu_calibration.h"

#include <gtest/gtest.h>

#include <cmath>
#include <limits>

namespace quadruped_deploy
{
namespace
{

ImuZeroConfig quickConfig()
{
    ImuZeroConfig config;
    config.warmup_sec = 0.0;
    config.duration_sec = 0.05;
    config.min_samples = 5;
    config.timeout_sec = 1.0;
    config.max_gap_sec = 0.03;
    return config;
}

Eigen::Quaterniond rollPitch(double roll, double pitch)
{
    return Eigen::AngleAxisd(pitch, Eigen::Vector3d::UnitY()) *
           Eigen::AngleAxisd(roll, Eigen::Vector3d::UnitX());
}

ImuSample sample(double time)
{
    ImuSample result;
    result.stamp = 1000.0 + time;
    result.accel.z() = 9.80665;
    return result;
}

TEST(ImuCalibrationTest, EstimatesTiltAndGyroBias)
{
    const auto tilt = rollPitch(0.03, -0.04);
    const Eigen::Vector3d bias(0.002, -0.003, 0.001);
    ImuCalibrator calibrator(quickConfig(), 0.0);
    for (int i = 0; i < 10; ++i) {
        auto value = sample(i * 0.01);
        value.orientation = tilt;
        value.gyro = bias;
        value.accel = tilt.conjugate() * value.accel;
        calibrator.add(value, i * 0.01);
    }
    ASSERT_EQ(calibrator.state(), ImuCalibrator::State::ready);
    EXPECT_LT(calibrator.result().corrected_from_uncalibrated.angularDistance(tilt), 1.0e-10);
    EXPECT_LT((calibrator.result().gyro_bias - bias).norm(), 1.0e-12);
}

TEST(ImuCalibrationTest, RejectsMotionAndEventuallyTimesOut)
{
    ImuCalibrator calibrator(quickConfig(), 0.0);
    for (int i = 0; i < 10; ++i) {
        auto value = sample(i * 0.01);
        value.gyro.x() = 0.2;
        calibrator.add(value, i * 0.01);
    }
    EXPECT_EQ(calibrator.state(), ImuCalibrator::State::collecting);
    EXPECT_EQ(calibrator.poll(1.1), ImuCalibrator::State::failed);
}

TEST(ImuCalibrationTest, HandlesQuaternionSignChanges)
{
    ImuCalibrator calibrator(quickConfig(), 0.0);
    for (int i = 0; i < 10; ++i) {
        auto value = sample(i * 0.01);
        if (i % 2 == 1) {
            value.orientation.coeffs() *= -1.0;
        }
        calibrator.add(value, i * 0.01);
    }
    EXPECT_EQ(calibrator.state(), ImuCalibrator::State::ready);
    EXPECT_LT(calibrator.result().corrected_from_uncalibrated.angularDistance(
                  Eigen::Quaterniond::Identity()), 1.0e-10);
}

TEST(ImuCalibrationTest, RejectsInvalidConfiguration)
{
    auto config = quickConfig();
    config.timeout_sec = config.duration_sec;
    EXPECT_THROW(config.validate(), std::runtime_error);
    config = quickConfig();
    config.max_gyro_std = std::numeric_limits<double>::quiet_NaN();
    EXPECT_THROW(config.validate(), std::runtime_error);
}

}  // namespace
}  // namespace quadruped_deploy

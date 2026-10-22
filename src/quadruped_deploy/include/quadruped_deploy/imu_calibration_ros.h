#pragma once

#include "quadruped_deploy/imu_calibration.h"

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>

namespace quadruped_deploy
{

double imuMonotonicSeconds();
bool readImuSample(const sensor_msgs::msg::Imu& message, ImuSample& sample);
bool freshImuStamp(const sensor_msgs::msg::Imu& message, double max_age);
sensor_msgs::msg::Imu correctImuMessage(const sensor_msgs::msg::Imu& message,
                                         const ImuZeroResult& result);

// Wait for a fresh corrected IMU frame before opening the motor backend.
bool waitForCalibratedImu(const rclcpp::Node::SharedPtr& node,
                          double timeout,
                          double max_age);

}  // namespace quadruped_deploy

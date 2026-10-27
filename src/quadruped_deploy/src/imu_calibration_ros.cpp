#include "quadruped_deploy/imu_calibration_ros.h"

#include <Eigen/Core>

#include <chrono>
#include <cmath>
#include <cstdint>
#include <stdexcept>

namespace quadruped_deploy
{

double imuMonotonicSeconds()
{
    return std::chrono::duration<double>(
        std::chrono::steady_clock::now().time_since_epoch()).count();
}

bool readImuSample(const sensor_msgs::msg::Imu& message, ImuSample& sample)
{
    sample.orientation = Eigen::Quaterniond(
        message.orientation.w, message.orientation.x,
        message.orientation.y, message.orientation.z);
    sample.gyro = Eigen::Vector3d(
        message.angular_velocity.x, message.angular_velocity.y,
        message.angular_velocity.z);
    sample.accel = Eigen::Vector3d(
        message.linear_acceleration.x, message.linear_acceleration.y,
        message.linear_acceleration.z);
    sample.stamp = rclcpp::Time(message.header.stamp).seconds();

    if (message.header.frame_id != "base_link" ||
        message.orientation_covariance[0] == -1.0 ||
        message.angular_velocity_covariance[0] == -1.0 ||
        message.linear_acceleration_covariance[0] == -1.0) {
        return false;
    }
    for (std::size_t i = 0U; i < 9U; ++i) {
        if (!std::isfinite(message.orientation_covariance[i]) ||
            !std::isfinite(message.angular_velocity_covariance[i]) ||
            !std::isfinite(message.linear_acceleration_covariance[i])) {
            return false;
        }
    }
    return sample.valid();
}

bool freshImuStamp(const sensor_msgs::msg::Imu& message, const double max_age)
{
    const std::int64_t stamp_ns =
        static_cast<std::int64_t>(message.header.stamp.sec) * 1000000000LL +
        static_cast<std::int64_t>(message.header.stamp.nanosec);
    if (stamp_ns <= 0 || !std::isfinite(max_age) || max_age <= 0.0) {
        return false;
    }
    // Do not subtract rclcpp::Time values from different clock domains. A
    // sensor_msgs timestamp is just an epoch value here; comparing nanoseconds
    // also works when the message was constructed with the default ROS clock.
    const std::int64_t now_ns = rclcpp::Clock(RCL_SYSTEM_TIME).now().nanoseconds();
    const double age = static_cast<double>(now_ns - stamp_ns) * 1.0e-9;
    return std::isfinite(age) && age >= -0.02 && age <= max_age;
}

sensor_msgs::msg::Imu correctImuMessage(const sensor_msgs::msg::Imu& message,
                                         const ImuZeroResult& result)
{
    ImuSample raw;
    if (!readImuSample(message, raw)) {
        throw std::runtime_error("invalid IMU message");
    }
    const ImuSample corrected = result.apply(raw);
    sensor_msgs::msg::Imu output = message;
    output.orientation.w = corrected.orientation.w();
    output.orientation.x = corrected.orientation.x();
    output.orientation.y = corrected.orientation.y();
    output.orientation.z = corrected.orientation.z();
    output.angular_velocity.x = corrected.gyro.x();
    output.angular_velocity.y = corrected.gyro.y();
    output.angular_velocity.z = corrected.gyro.z();
    output.linear_acceleration.x = corrected.accel.x();
    output.linear_acceleration.y = corrected.accel.y();
    output.linear_acceleration.z = corrected.accel.z();

    const Eigen::Matrix3d rotation =
        result.corrected_from_uncalibrated.toRotationMatrix();
    auto rotate_covariance = [&rotation](std::array<double, 9>& covariance) {
        if (covariance[0] == -1.0) {
            return;
        }
        Eigen::Map<Eigen::Matrix<double, 3, 3, Eigen::RowMajor>> matrix(
            covariance.data());
        matrix = (rotation * matrix * rotation.transpose()).eval();
    };
    rotate_covariance(output.orientation_covariance);
    rotate_covariance(output.angular_velocity_covariance);
    rotate_covariance(output.linear_acceleration_covariance);
    return output;
}

bool waitForCalibratedImu(const rclcpp::Node::SharedPtr& node,
                          const double timeout,
                          const double max_age)
{
    if (node == nullptr || !std::isfinite(timeout) || timeout <= 0.0) {
        return false;
    }

    bool ready = false;
    const auto subscription = node->create_subscription<sensor_msgs::msg::Imu>(
        "/imu/data", rclcpp::SensorDataQoS().keep_last(1),
        [&ready, max_age](const sensor_msgs::msg::Imu::ConstSharedPtr& message) {
            if (message == nullptr || !freshImuStamp(*message, max_age)) {
                return;
            }
            ImuSample sample;
            ready = readImuSample(*message, sample);
        });

    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(node);
    const double deadline = imuMonotonicSeconds() + timeout;
    RCLCPP_INFO(node->get_logger(),
                "[IMU Zero] waiting for fresh corrected IMU data before motor initialization");
    while (rclcpp::ok() && !ready && imuMonotonicSeconds() < deadline) {
        executor.spin_some(std::chrono::milliseconds(10));
    }
    executor.remove_node(node);
    if (!ready) {
        RCLCPP_ERROR(node->get_logger(),
                     "[IMU Zero] no fresh calibrated IMU; refusing motor initialization");
    }
    return rclcpp::ok() && ready;
}

}  // namespace quadruped_deploy

#include "quadruped_deploy/imu_calibration_ros.h"

#include <fcntl.h>
#include <sys/file.h>
#include <unistd.h>

#include <ctime>
#include <cstdio>
#include <memory>
#include <stdexcept>
#include <string>

namespace
{

std::string utcNow()
{
    const std::time_t now = std::time(nullptr);
    std::tm utc{};
    gmtime_r(&now, &utc);
    char value[32]{};
    std::strftime(value, sizeof(value), "%Y-%m-%dT%H:%M:%SZ", &utc);
    return value;
}

class ImuCalibrationNode final : public rclcpp::Node
{
public:
    ImuCalibrationNode()
        : rclcpp::Node("imu_calibration_node")
    {
        declare_parameter<std::string>("imu_zero_config_path", "");
        declare_parameter<bool>("calibrate_only", false);
        config_path_ = get_parameter("imu_zero_config_path").as_string();
        calibrate_only_ = get_parameter("calibrate_only").as_bool();
        if (config_path_.empty()) {
            throw std::runtime_error("imu_zero_config_path is required");
        }

        config_ = quadruped_deploy::ImuZeroConfig::load(config_path_, &document_);
        calibrator_ = std::make_unique<quadruped_deploy::ImuCalibrator>(
            config_, quadruped_deploy::imuMonotonicSeconds());
        publisher_ = create_publisher<sensor_msgs::msg::Imu>(
            "/imu/data", rclcpp::SensorDataQoS().keep_last(2));
        subscriber_ = create_subscription<sensor_msgs::msg::Imu>(
            "/imu/data_uncalibrated", rclcpp::SensorDataQoS().keep_last(100),
            std::bind(&ImuCalibrationNode::onImu, this, std::placeholders::_1));
        timer_ = create_wall_timer(
            std::chrono::milliseconds(50),
            std::bind(&ImuCalibrationNode::onTimer, this));

        RCLCPP_INFO(get_logger(),
                    "[IMU Zero] keep body LEVEL and STILL; warmup %.1fs, collect >= %.1fs / %zu samples, timeout %.1fs",
                    config_.warmup_sec, config_.duration_sec,
                    config_.min_samples, config_.timeout_sec);
    }

    bool succeeded() const noexcept
    {
        return persisted_ && !failed_;
    }

private:
    void onImu(const sensor_msgs::msg::Imu::ConstSharedPtr& message)
    {
        if (failed_ || (calibrate_only_ && persisted_) || message == nullptr) {
            return;
        }
        quadruped_deploy::ImuSample sample;
        if (!quadruped_deploy::readImuSample(*message, sample) ||
            !quadruped_deploy::freshImuStamp(*message, config_.max_gap_sec)) {
            calibrator_->reject("invalid, stale or wrong-frame IMU sample");
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000,
                                 "[IMU Zero] invalid/stale IMU sample discarded");
            return;
        }

        if (!persisted_) {
            calibrator_->add(sample, quadruped_deploy::imuMonotonicSeconds());
            if (calibrator_->state() == quadruped_deploy::ImuCalibrator::State::ready) {
                try {
                    quadruped_deploy::saveImuZero(
                        config_path_, document_, calibrator_->result(), utcNow());
                    persisted_ = true;
                    const auto& bias = calibrator_->result().gyro_bias;
                    RCLCPP_INFO(get_logger(),
                                "[IMU Zero] calibration saved to %s; %zu samples, gyro bias=(%.6f, %.6f, %.6f) rad/s",
                                config_path_.c_str(), calibrator_->result().sample_count,
                                bias.x(), bias.y(), bias.z());
                } catch (const std::exception& error) {
                    failed_ = true;
                    RCLCPP_ERROR(get_logger(), "[IMU Zero] saving calibration failed: %s",
                                 error.what());
                    return;
                }
            } else {
                RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 1000,
                                     "[IMU Zero] %s", calibrator_->reason().c_str());
            }
        }

        if (persisted_ && !calibrate_only_) {
            publisher_->publish(
                quadruped_deploy::correctImuMessage(*message, calibrator_->result()));
        }
    }

    void onTimer()
    {
        if (failed_) {
            rclcpp::shutdown();
            return;
        }
        if (calibrate_only_ && persisted_) {
            rclcpp::shutdown();
            return;
        }
        if (subscriber_->get_publisher_count() > 1U) {
            failed_ = true;
            RCLCPP_ERROR(get_logger(),
                         "[IMU Zero] multiple uncalibrated IMU publishers; refusing mixed sources");
            return;
        }
        if (!persisted_ && calibrator_->poll(quadruped_deploy::imuMonotonicSeconds()) ==
                               quadruped_deploy::ImuCalibrator::State::failed) {
            failed_ = true;
            RCLCPP_ERROR(get_logger(), "[IMU Zero] %s", calibrator_->reason().c_str());
        }
    }

    std::string config_path_;
    bool calibrate_only_{false};
    bool persisted_{false};
    bool failed_{false};
    quadruped_deploy::ImuZeroConfig config_{};
    YAML::Node document_;
    std::unique_ptr<quadruped_deploy::ImuCalibrator> calibrator_;
    rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr publisher_;
    rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr subscriber_;
    rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace

int main(int argc, char** argv)
{
    const std::string lock_path = "/tmp/sim2real-imu-calibrator-" +
                                  std::to_string(::getuid()) + ".lock";
    const int lock_fd = ::open(lock_path.c_str(), O_CREAT | O_RDWR | O_CLOEXEC | O_NOFOLLOW, 0600);
    if (lock_fd < 0 || ::flock(lock_fd, LOCK_EX | LOCK_NB) != 0) {
        if (lock_fd >= 0) {
            ::close(lock_fd);
        }
        return 1;
    }

    rclcpp::init(argc, argv);
    int exit_code = 1;
    try {
        auto node = std::make_shared<ImuCalibrationNode>();
        rclcpp::spin(node);
        exit_code = node->succeeded() ? 0 : 1;
    } catch (const std::exception& error) {
        std::fprintf(stderr, "[IMU Zero] %s\n", error.what());
    }
    if (rclcpp::ok()) {
        rclcpp::shutdown();
    }
    ::close(lock_fd);
    return exit_code;
}

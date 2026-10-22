#pragma once

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <yaml-cpp/yaml.h>
#include <cstddef>
#include <string>

namespace quadruped_deploy {

struct ImuZeroConfig {
    double reference_roll_deg{0.0}, reference_pitch_deg{0.0};
    double warmup_sec{2.0}, duration_sec{3.0}, timeout_sec{20.0};
    std::size_t min_samples{200};
    double max_gap_sec{0.2}, max_gyro_norm{0.1}, max_gyro_std{0.01};
    double max_orientation_change_deg{1.0}, gravity{9.80665};
    double max_accel_norm_error{0.5};
    void validate() const;
    static ImuZeroConfig load(const std::string& path, YAML::Node* document = nullptr);
};

struct ImuSample {
    Eigen::Quaterniond orientation{Eigen::Quaterniond::Identity()};
    Eigen::Vector3d gyro{Eigen::Vector3d::Zero()};
    Eigen::Vector3d accel{Eigen::Vector3d::Zero()};
    double stamp{0.0};
    bool valid() const;
};

struct ImuZeroResult {
    Eigen::Quaterniond corrected_from_uncalibrated{Eigen::Quaterniond::Identity()};
    Eigen::Vector3d gyro_bias{Eigen::Vector3d::Zero()};
    std::size_t sample_count{0};
    double duration_sec{0.0};
    ImuSample apply(const ImuSample& raw) const;
};

// No ROS/hardware dependencies. All elapsed times are monotonic seconds.
class ImuCalibrator {
public:
    enum class State { collecting, ready, failed };
    ImuCalibrator(const ImuZeroConfig& config, double started_at);
    State add(const ImuSample& sample, double now);
    State poll(double now);
    void reject(const std::string& reason);
    State state() const { return state_; }
    const ImuZeroResult& result() const { return result_; }
    const std::string& reason() const { return reason_; }
private:
    void clearWindow();
    ImuZeroConfig config_;
    State state_{State::collecting};
    double started_at_, first_valid_{-1.0}, last_received_{-1.0}, last_stamp_{0.0};
    double window_start_{0.0};
    std::size_t count_{0};
    Eigen::Quaterniond first_orientation_{Eigen::Quaterniond::Identity()};
    Eigen::Matrix4d quaternion_sum_{Eigen::Matrix4d::Zero()};
    Eigen::Vector3d gyro_mean_{Eigen::Vector3d::Zero()};
    Eigen::Vector3d gyro_m2_{Eigen::Vector3d::Zero()};
    ImuZeroResult result_;
    std::string reason_{"waiting for fresh IMU data"};
};

// Writes a sibling temporary file, fsyncs it, then atomically renames it.
// Throws on failure before rename, leaving the previous file untouched.
void saveImuZero(const std::string& path, const YAML::Node& document,
                 const ImuZeroResult& result, const std::string& timestamp_utc);
}  // namespace quadruped_deploy

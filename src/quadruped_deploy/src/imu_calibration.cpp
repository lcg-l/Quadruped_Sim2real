#include "quadruped_deploy/imu_calibration.h"
#include <Eigen/Eigenvalues>
#include <algorithm>
#include <cerrno>
#include <cmath>
#include <cstring>
#include <fcntl.h>
#include <stdexcept>
#include <sys/stat.h>
#include <unistd.h>
#include <vector>

namespace quadruped_deploy {
namespace {
constexpr double kRad = 3.14159265358979323846 / 180.0;
bool positive(double value) { return std::isfinite(value) && value > 0.0; }
Eigen::Quaterniond rpy(double roll, double pitch, double yaw) {
    return Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()) *
           Eigen::AngleAxisd(pitch, Eigen::Vector3d::UnitY()) *
           Eigen::AngleAxisd(roll, Eigen::Vector3d::UnitX());
}
std::runtime_error ioError(const std::string& what) {
    return std::runtime_error(what + ": " + std::strerror(errno));
}
}

void ImuZeroConfig::validate() const {
    if (!std::isfinite(reference_roll_deg) || !std::isfinite(reference_pitch_deg) ||
        std::abs(reference_roll_deg) >= 90.0 || std::abs(reference_pitch_deg) >= 90.0 ||
        !std::isfinite(warmup_sec) || warmup_sec < 0.0 || !positive(duration_sec) ||
        !positive(timeout_sec) || timeout_sec <= warmup_sec + duration_sec ||
        min_samples < 2 || min_samples > 100000 || !positive(max_gap_sec) ||
        !positive(max_gyro_norm) || !positive(max_gyro_std) ||
        !positive(max_orientation_change_deg) || max_orientation_change_deg >= 90.0 ||
        !positive(gravity) || !positive(max_accel_norm_error)) {
        throw std::runtime_error("invalid IMU calibration reference, sampling or stationary settings");
    }
}

ImuZeroConfig ImuZeroConfig::load(const std::string& path, YAML::Node* document) {
    const YAML::Node doc = YAML::LoadFile(path);
    if (doc["schema_version"].as<int>() != 1) {
        throw std::runtime_error("unsupported IMU zero schema_version");
    }
    ImuZeroConfig c;
    c.reference_roll_deg = doc["reference"]["roll_deg"].as<double>();
    c.reference_pitch_deg = doc["reference"]["pitch_deg"].as<double>();
    const auto s = doc["sampling"];
    c.warmup_sec = s["warmup_sec"].as<double>();
    c.duration_sec = s["duration_sec"].as<double>();
    const int count = s["min_samples"].as<int>();
    if (count < 2) throw std::runtime_error("min_samples must be at least 2");
    c.min_samples = static_cast<std::size_t>(count);
    c.timeout_sec = s["timeout_sec"].as<double>();
    c.max_gap_sec = s["max_gap_sec"].as<double>();
    const auto t = doc["stationary"];
    c.max_gyro_norm = t["max_gyro_norm_rad_s"].as<double>();
    c.max_gyro_std = t["max_gyro_std_rad_s"].as<double>();
    c.max_orientation_change_deg = t["max_orientation_change_deg"].as<double>();
    c.gravity = t["gravity_m_s2"].as<double>();
    c.max_accel_norm_error = t["max_accel_norm_error_m_s2"].as<double>();
    c.validate();
    if (document) *document = YAML::Clone(doc);
    return c;
}

bool ImuSample::valid() const {
    return orientation.coeffs().allFinite() && std::isfinite(orientation.norm()) && orientation.norm() > 1.0e-6 &&
           gyro.allFinite() && accel.allFinite() && std::isfinite(stamp) && stamp > 0.0;
}

ImuSample ImuZeroResult::apply(const ImuSample& raw) const {
    ImuSample output = raw;
    output.orientation = (raw.orientation.normalized() *
                          corrected_from_uncalibrated.conjugate()).normalized();
    output.gyro = corrected_from_uncalibrated * (raw.gyro - gyro_bias);
    output.accel = corrected_from_uncalibrated * raw.accel;
    return output;
}

ImuCalibrator::ImuCalibrator(const ImuZeroConfig& config, double started_at)
    : config_(config), started_at_(started_at) {
    config_.validate();
    if (!std::isfinite(started_at)) throw std::runtime_error("invalid start time");
}

void ImuCalibrator::clearWindow() {
    count_ = 0;
    quaternion_sum_.setZero();
    gyro_mean_.setZero();
    gyro_m2_.setZero();
}

void ImuCalibrator::reject(const std::string& reason) {
    if (state_ != State::collecting) return;
    clearWindow();
    reason_ = reason;
}

ImuCalibrator::State ImuCalibrator::poll(double now) {
    if (state_ != State::collecting) return state_;
    if (!std::isfinite(now) || now < started_at_ || now - started_at_ >= config_.timeout_sec) {
        state_ = State::failed;
        reason_ = "IMU calibration timed out: " + reason_;
    } else if (last_received_ >= 0.0 && now - last_received_ > config_.max_gap_sec) {
        reject("IMU data interrupted; restarting stationary window");
    }
    return state_;
}

ImuCalibrator::State ImuCalibrator::add(const ImuSample& sample, double now) {
    if (poll(now) != State::collecting) return state_;
    if (!sample.valid()) {
        reject("invalid IMU quaternion, vector or timestamp");
        return state_;
    }
    if (sample.stamp <= last_stamp_ || (last_received_ >= 0.0 && now <= last_received_)) {
        reject("IMU timestamp repeated or moved backwards");
        // Permit recovery after a driver/clock restart, but do not count this frame.
        last_stamp_ = sample.stamp;
        last_received_ = now;
        return state_;
    }
    if (last_stamp_ > 0.0 && sample.stamp - last_stamp_ > config_.max_gap_sec) {
        reject("IMU source timestamp gap; restarting stationary window");
    }
    last_stamp_ = sample.stamp;
    last_received_ = now;
    if (first_valid_ < 0.0) first_valid_ = now;
    if (now - first_valid_ < config_.warmup_sec) {
        reason_ = "warming up IMU";
        return state_;
    }
    if (sample.gyro.norm() > config_.max_gyro_norm ||
        std::abs(sample.accel.norm() - config_.gravity) > config_.max_accel_norm_error) {
        reject("robot moving or acceleration not near gravity; keep body level and still");
        return state_;
    }
    const auto q = sample.orientation.normalized();
    if (count_ == 0) {
        window_start_ = now;
        first_orientation_ = q;
    } else if (first_orientation_.angularDistance(q) > config_.max_orientation_change_deg * kRad) {
        reject("orientation changed; restarting stationary window");
        return state_;
    }
    ++count_;
    const Eigen::Vector3d delta = sample.gyro - gyro_mean_;
    gyro_mean_ += delta / static_cast<double>(count_);
    gyro_m2_ += delta.cwiseProduct(sample.gyro - gyro_mean_);
    const Eigen::Vector3d variance = gyro_m2_ / static_cast<double>(count_);
    if (variance.maxCoeff() > config_.max_gyro_std * config_.max_gyro_std) {
        reject("gyro variance too high; restarting stationary window");
        return state_;
    }
    // Markley quaternion mean: invariant to q versus -q.
    quaternion_sum_ += q.coeffs() * q.coeffs().transpose();  // Eigen order: xyzw.
    reason_ = "collecting stationary IMU samples";
    if (count_ < config_.min_samples || now - window_start_ < config_.duration_sec) return state_;

    Eigen::SelfAdjointEigenSolver<Eigen::Matrix4d> solver(quaternion_sum_);
    if (solver.info() != Eigen::Success) {
        state_ = State::failed;
        reason_ = "quaternion mean failed";
        return state_;
    }
    Eigen::Quaterniond mean;
    mean.coeffs() = solver.eigenvectors().col(3);
    mean.normalize();
    const auto matrix = mean.toRotationMatrix();
    // Heading is not observable from a level pose. Retain the existing heading
    // reference and estimate only the remaining fixed body-frame tilt error.
    if (std::hypot(matrix(0, 0), matrix(1, 0)) < 1.0e-6) {
        state_ = State::failed;
        reason_ = "IMU attitude is singular; check fixed mounting transform";
        return state_;
    }
    const double yaw = std::atan2(matrix(1, 0), matrix(0, 0));
    const auto reference = rpy(config_.reference_roll_deg * kRad,
                               config_.reference_pitch_deg * kRad, yaw);
    result_.corrected_from_uncalibrated = (reference.conjugate() * mean).normalized();
    if (result_.corrected_from_uncalibrated.w() < 0.0)
        result_.corrected_from_uncalibrated.coeffs() *= -1.0;
    result_.gyro_bias = gyro_mean_;
    result_.sample_count = count_;
    result_.duration_sec = now - window_start_;
    state_ = State::ready;
    reason_ = "calibration collected; must persist before publishing";
    return state_;
}

void saveImuZero(const std::string& path, const YAML::Node& document,
                 const ImuZeroResult& result, const std::string& timestamp_utc) {
    YAML::Node doc = YAML::Clone(document);
    auto saved = doc["last_calibration"];
    saved["valid"] = true;
    saved["timestamp_utc"] = timestamp_utc;
    saved["sample_count"] = result.sample_count;
    saved["duration_sec"] = result.duration_sec;
    const auto& q = result.corrected_from_uncalibrated;
    saved["q_corrected_from_uncalibrated_wxyz"] = std::vector<double>{q.w(), q.x(), q.y(), q.z()};
    saved["gyro_bias_uncalibrated_rad_s"] = std::vector<double>{
        result.gyro_bias.x(), result.gyro_bias.y(), result.gyro_bias.z()};
    YAML::Emitter emitter;
    emitter.SetDoublePrecision(17);
    emitter << doc;
    if (!emitter.good()) throw std::runtime_error("cannot serialize IMU calibration");
    const std::string output =
        "# IMU zero: keep body level and still before every deployment.\n"
        "# Results are diagnostic only; every launch recalibrates. Quaternion: wxyz.\n"
        "# Gyro bias: rad/s in the mounted, uncalibrated body frame.\n" +
        std::string(emitter.c_str()) + "\n";
    std::vector<char> temporary(path.begin(), path.end());
    const std::string suffix = ".tmp.XXXXXX";
    temporary.insert(temporary.end(), suffix.begin(), suffix.end());
    temporary.push_back('\0');
    int fd = ::mkstemp(temporary.data());
    if (fd < 0) throw ioError("cannot create IMU zero temporary file");
    try {
        struct stat original{};
        if (::stat(path.c_str(), &original) != 0) throw ioError("cannot stat IMU zero config");
        if (::fchmod(fd, original.st_mode & 0777) != 0) throw ioError("cannot preserve config permissions");
        std::size_t offset = 0;
        while (offset < output.size()) {
            const auto written = ::write(fd, output.data() + offset, output.size() - offset);
            if (written < 0 && errno == EINTR) continue;
            if (written <= 0) throw ioError("cannot write IMU zero config");
            offset += static_cast<std::size_t>(written);
        }
        if (::fsync(fd) != 0) throw ioError("cannot sync IMU zero config");
        if (::close(fd) != 0) { fd = -1; throw ioError("cannot close IMU zero config"); }
        fd = -1;
        if (::rename(temporary.data(), path.c_str()) != 0) throw ioError("cannot replace IMU zero config");
    } catch (...) {
        if (fd >= 0) ::close(fd);
        ::unlink(temporary.data());
        throw;
    }
}
}  // namespace quadruped_deploy

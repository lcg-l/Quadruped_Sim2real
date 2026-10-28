#include "quadruped_deploy/observation_synchronizer.h"

#include <algorithm>
#include <cmath>
#include <iterator>
#include <numeric>

namespace quadruped_deploy
{
namespace
{

bool fail(std::string* error, const char* reason)
{
    if (error != nullptr) {
        *error = reason;
    }
    return false;
}

template <std::size_t N>
bool finite(const std::array<double, N>& values)
{
    return std::all_of(values.begin(), values.end(),
                       [](double value) { return std::isfinite(value); });
}

bool normalize(ObservationSynchronizer::Vec3& vector)
{
    const double norm = std::hypot(vector[0], vector[1], vector[2]);
    if (!std::isfinite(norm) || norm < 1.0e-6) {
        return false;
    }
    for (double& value : vector) {
        value /= norm;
    }
    return true;
}

bool normalize(ObservationSynchronizer::Quaternion& quaternion)
{
    const double norm = std::sqrt(quaternion[0] * quaternion[0] +
                                  quaternion[1] * quaternion[1] +
                                  quaternion[2] * quaternion[2] +
                                  quaternion[3] * quaternion[3]);
    if (!std::isfinite(norm) || norm < 1.0e-6) return false;
    for (double& value : quaternion) value /= norm;
    return true;
}

template <typename Sample>
bool bracket(const std::deque<Sample>& samples, const double time,
             const double now, const double max_age,
             const Sample*& lower, const Sample*& upper)
{
    const auto right = std::lower_bound(
        samples.begin(), samples.end(), time,
        [](const Sample& sample, double stamp) { return sample.time < stamp; });
    if (right == samples.end()) {
        return false;
    }
    upper = &*right;
    if (right->time == time) {
        lower = upper;
    } else {
        if (right == samples.begin()) {
            return false;
        }
        lower = &*std::prev(right);
    }
    return now - lower->time <= max_age &&
           upper->time - lower->time <= max_age;
}

double fraction(double time, double lower, double upper)
{
    return upper > lower ? (time - lower) / (upper - lower) : 0.0;
}

double interpolate(double lower, double upper, double alpha)
{
    return (1.0 - alpha) * lower + alpha * upper;
}

}  // 命名空间结束。

void ObservationSynchronizer::pushJoints(
    const Joints& position, const Joints& velocity, const Joints& received_at,
    const Sequences& sequence, const std::uint64_t topology_generation)
{
    std::lock_guard<std::mutex> lock(mutex_);
    if (have_topology_ && topology_generation < topology_generation_) {
        return;
    }
    if (!have_topology_ || topology_generation_ != topology_generation) {
        for (auto& samples : joints_) {
            samples.clear();
        }
        topology_generation_ = topology_generation;
        have_topology_ = true;
    }
    for (std::size_t i = 0U; i < kJointCount; ++i) {
        auto& samples = joints_[i];
        if (sequence[i] == 0U || !std::isfinite(received_at[i]) ||
            received_at[i] <= 0.0 || !std::isfinite(position[i]) ||
            !std::isfinite(velocity[i])) {
            continue;
        }
        // 以 1 kHz 读取 SDK 缓存不能被当作产生了新测量。
        if (!samples.empty() &&
            (sequence[i] <= samples.back().sequence ||
             received_at[i] <= samples.back().time)) {
            continue;
        }
        samples.push_back({received_at[i], position[i], velocity[i], sequence[i]});
        if (samples.size() > 64U) {
            samples.pop_front();
        }
    }
}

void ObservationSynchronizer::pushImu(
    const double received_at, const Vec3& angular_velocity,
    const Vec3& projected_gravity, const Quaternion& orientation)
{
    Vec3 gravity = projected_gravity;
    Quaternion quaternion = orientation;
    if (!std::isfinite(received_at) || received_at <= 0.0 ||
        !finite(angular_velocity) || !finite(gravity) || !finite(quaternion) ||
        !normalize(gravity) || !normalize(quaternion)) {
        return;
    }
    std::lock_guard<std::mutex> lock(mutex_);
    if (!imu_.empty() && received_at <= imu_.back().time) {
        return;
    }
    imu_.push_back({received_at, angular_velocity, gravity, quaternion});
    if (imu_.size() > 256U) {
        imu_.pop_front();
    }
}

void ObservationSynchronizer::pushImu(
    const double received_at, const Vec3& angular_velocity,
    const Vec3& projected_gravity)
{
    pushImu(received_at, angular_velocity, projected_gravity,
            Quaternion{{1.0, 0.0, 0.0, 0.0}});
}

bool ObservationSynchronizer::sample(
    const double now, const double after_time, const double max_age,
    Frame& output, std::string* error) const
{
    if (error != nullptr) {
        error->clear();
    }
    if (!std::isfinite(now) || !std::isfinite(after_time) ||
        !std::isfinite(max_age) || now <= 0.0 || after_time < 0.0 || max_age <= 0.0) {
        return fail(error, "invalid observation synchronization time bounds");
    }
    std::lock_guard<std::mutex> lock(mutex_);
    if (imu_.empty()) {
        return fail(error, "waiting for IMU samples");
    }
    // 调用者捕获 now 后，生产者可能追加样本。即使该样本可作为插值包围点，参考时间仍不得超过 now。
    double time = std::min(now, imu_.back().time);
    for (const auto& samples : joints_) {
        if (samples.empty()) {
            return fail(error, "waiting for all 12 joint samples");
        }
        time = std::min(time, samples.back().time);
    }
    if (time <= after_time) {
        return fail(error, "no new common observation time");
    }
    if (now - time > max_age) {
        return fail(error, "common observation time is stale");
    }

    Frame frame{};
    frame.time = time;
    frame.oldest_source_time = time;
    frame.topology_generation = topology_generation_;
    for (std::size_t i = 0U; i < kJointCount; ++i) {
        const JointSample* lower = nullptr;
        const JointSample* upper = nullptr;
        if (!bracket(joints_[i], time, now, max_age, lower, upper)) {
            return fail(error, "joint interpolation requires fresh enclosing samples");
        }
        const double alpha = fraction(time, lower->time, upper->time);
        frame.position[i] = interpolate(lower->position, upper->position, alpha);
        frame.velocity[i] = interpolate(lower->velocity, upper->velocity, alpha);
        frame.joint_received_at[i] = upper->time;
        frame.joint_sequence[i] = upper->sequence;
        frame.oldest_source_time = std::min(frame.oldest_source_time, lower->time);
        frame.max_interpolation_span = std::max(
            frame.max_interpolation_span, upper->time - lower->time);
    }
    const ImuSample* lower = nullptr;
    const ImuSample* upper = nullptr;
    if (!bracket(imu_, time, now, max_age, lower, upper)) {
        return fail(error, "IMU interpolation requires fresh enclosing samples");
    }
    const double alpha = fraction(time, lower->time, upper->time);
    for (std::size_t i = 0U; i < 3U; ++i) {
        frame.angular_velocity[i] = interpolate(
            lower->angular_velocity[i], upper->angular_velocity[i], alpha);
        frame.projected_gravity[i] = interpolate(
            lower->projected_gravity[i], upper->projected_gravity[i], alpha);
    }
    frame.orientation = lower->orientation;
    const double quaternion_dot = std::inner_product(
        lower->orientation.begin(), lower->orientation.end(),
        upper->orientation.begin(), 0.0);
    const double sign = quaternion_dot < 0.0 ? -1.0 : 1.0;
    for (std::size_t i = 0U; i < 4U; ++i) {
        frame.orientation[i] = interpolate(
            lower->orientation[i], sign * upper->orientation[i], alpha);
    }
    if (!normalize(frame.orientation)) {
        return fail(error, "invalid interpolated IMU orientation");
    }
    if (!normalize(frame.projected_gravity)) {
        return fail(error, "invalid interpolated gravity direction");
    }
    frame.imu_received_at = upper->time;
    frame.oldest_source_time = std::min(frame.oldest_source_time, lower->time);
    frame.max_interpolation_span = std::max(
        frame.max_interpolation_span, upper->time - lower->time);
    output = frame;
    return true;
}

}  // 命名空间结束：quadruped_deploy

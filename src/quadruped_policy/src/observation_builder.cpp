#include "quadruped_policy/observation_builder.h"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace quadruped_policy
{
namespace
{

constexpr float kTwoPi = 6.28318530717958647692F;

void copyArray(const Vec3& source, ObservationFrame& target, std::size_t offset)
{
    std::copy(source.begin(), source.end(), target.begin() + offset);
}

bool finiteInput(const ObservationInput& input) noexcept
{
    return allFinite(input.base_angular_velocity) &&
           allFinite(input.projected_gravity) && allFinite(input.command) &&
           allFinite(input.joint_position) && allFinite(input.joint_velocity) &&
           allFinite(input.last_action) &&
           std::isfinite(input.policy_time);
}

void setError(std::string* error, const char* message)
{
    if (error != nullptr) {
        *error = message;
    }
}

}  // 命名空间结束。

ObservationBuilder::ObservationBuilder(float phase_period_seconds,
                                       float moving_command_threshold,
                                       JointArray default_joint_position,
                                       const Layout layout)
    : phase_period_seconds_(phase_period_seconds),
      moving_command_threshold_(moving_command_threshold),
      default_joint_position_(default_joint_position),
      layout_(layout)
{
    if (!std::isfinite(static_cast<double>(phase_period_seconds_)) ||
        phase_period_seconds_ <= 0.0F) {
        throw std::invalid_argument("phase period must be finite and positive");
    }
    if (!std::isfinite(static_cast<double>(moving_command_threshold_)) ||
        moving_command_threshold_ < 0.0F) {
        throw std::invalid_argument(
            "moving command threshold must be finite and non-negative");
    }
    if (!allFinite(default_joint_position_)) {
        throw std::invalid_argument("default joint position must be finite");
    }
}

ObservationFrame ObservationBuilder::build(const ObservationInput& input) const
{
    ObservationFrame frame{};
    std::string error;
    if (!tryBuild(input, frame, &error)) {
        throw std::invalid_argument(error.empty() ? "invalid observation input"
                                                   : error);
    }
    return frame;
}

bool ObservationBuilder::tryBuild(const ObservationInput& input,
                                  ObservationFrame& frame,
                                  std::string* error) const
{
    if (error != nullptr) {
        error->clear();
    }
    if (!finiteInput(input)) {
        setError(error, "observation source contains a non-finite value");
        return false;
    }

    const float command_magnitude =
        std::hypot(input.command[0], input.command[1]) +
        std::fabs(input.command[2]);
    float phase_sin = 0.0F;
    float phase_cos = 0.0F;
    if (command_magnitude > moving_command_threshold_) {
        // 使用 fmod 而不是整数步计数，使回放调用者可传入测得的已运行时间；同时将负回放时间归一化到 [0, period)。
        double phase_time =
            std::fmod(input.policy_time,
                      static_cast<double>(phase_period_seconds_));
        if (phase_time < 0.0) {
            phase_time += static_cast<double>(phase_period_seconds_);
        }
        const float angle = static_cast<float>(
            kTwoPi * phase_time / static_cast<double>(phase_period_seconds_));
        phase_sin = std::sin(angle);
        phase_cos = std::cos(angle);
    }

    // HIM 与 SuperMimic 的单帧字段顺序不同；两者都使用同一份原始传感器快照。
    copyArray(input.base_angular_velocity, frame, 0);
    copyArray(input.projected_gravity, frame, 3);
    if (layout_ == Layout::Him) {
        copyArray(input.command, frame, 6);
        frame[9] = phase_sin;
        frame[10] = phase_cos;
        for (std::size_t i = 0U; i < kNumJoints; ++i) {
            frame[11U + i] = input.joint_position[i] - default_joint_position_[i];
            frame[23U + i] = input.joint_velocity[i];
            frame[35U + i] = input.last_action[i];
        }
    } else {
        for (std::size_t i = 0U; i < kNumJoints; ++i) {
            frame[6U + i] = input.joint_position[i] - default_joint_position_[i];
            frame[18U + i] = input.joint_velocity[i];
            frame[30U + i] = input.last_action[i];
        }
        copyArray(input.command, frame, 42);
        frame[45] = phase_sin;
        frame[46] = phase_cos;
    }

    if (!allFinite(frame)) {
        setError(error, "constructed observation contains a non-finite value");
        return false;
    }
    return true;
}

}  // 命名空间结束：quadruped_policy

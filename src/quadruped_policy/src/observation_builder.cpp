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

}  // namespace

ObservationBuilder::ObservationBuilder(float phase_period_seconds,
                                       float moving_command_threshold,
                                       JointArray default_joint_position)
    : phase_period_seconds_(phase_period_seconds),
      moving_command_threshold_(moving_command_threshold),
      default_joint_position_(default_joint_position)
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

    // The actor term order is a wire contract.  Keep these offsets explicit
    // instead of deriving them from a configurable term list.
    copyArray(input.base_angular_velocity, frame, 0);
    copyArray(input.projected_gravity, frame, 3);
    copyArray(input.command, frame, 6);

    const float command_magnitude =
        std::hypot(input.command[0], input.command[1]) +
        std::fabs(input.command[2]);
    if (command_magnitude > moving_command_threshold_) {
        // fmod is used rather than integer step counting so replay callers
        // can supply a measured elapsed time.  Normalize negative replay
        // timestamps into [0, period) as a convenience.
        double phase_time =
            std::fmod(input.policy_time,
                      static_cast<double>(phase_period_seconds_));
        if (phase_time < 0.0) {
            phase_time += static_cast<double>(phase_period_seconds_);
        }
        const float angle = static_cast<float>(
            kTwoPi * phase_time / static_cast<double>(phase_period_seconds_));
        frame[9] = std::sin(angle);
        frame[10] = std::cos(angle);
    } else {
        frame[9] = 0.0F;
        frame[10] = 0.0F;
    }

    for (std::size_t i = 0; i < kNumJoints; ++i) {
        frame[11 + i] = input.joint_position[i] - default_joint_position_[i];
        frame[23 + i] = input.joint_velocity[i];
        frame[35 + i] = input.last_action[i];
    }

    if (!allFinite(frame)) {
        setError(error, "constructed observation contains a non-finite value");
        return false;
    }
    return true;
}

}  // namespace quadruped_policy

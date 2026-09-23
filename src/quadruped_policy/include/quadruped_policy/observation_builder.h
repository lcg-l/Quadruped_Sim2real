#ifndef QUADRUPED_POLICY_OBSERVATION_BUILDER_H_
#define QUADRUPED_POLICY_OBSERVATION_BUILDER_H_

#include <string>

#include "quadruped_policy/policy_types.h"

namespace quadruped_policy
{

// Builds the actor frame exactly as configured in
// ri_4438_him_env_cfg.py.  This class does not normalize, clip, or add the
// training-time corruption noise; the exported ONNX graph owns its
// observation normalizer and real sensors supply the uncorrupted values.
class ObservationBuilder
{
public:
    explicit ObservationBuilder(
        float phase_period_seconds = kPhasePeriodSeconds,
        float moving_command_threshold = kMovingCommandThreshold,
        JointArray default_joint_position = kDefaultJointPosition);

    ObservationFrame build(const ObservationInput& input) const;

    // Safe form used by a runtime safety gate.  It rejects non-finite source
    // values and invalid policy time without changing valid values.
    bool tryBuild(const ObservationInput& input,
                  ObservationFrame& frame,
                  std::string* error = nullptr) const;

    float phasePeriodSeconds() const noexcept { return phase_period_seconds_; }
    float movingCommandThreshold() const noexcept
    {
        return moving_command_threshold_;
    }
    const JointArray& defaultJointPosition() const noexcept
    {
        return default_joint_position_;
    }

private:
    float phase_period_seconds_;
    float moving_command_threshold_;
    JointArray default_joint_position_;
};

}  // namespace quadruped_policy

#endif  // QUADRUPED_POLICY_OBSERVATION_BUILDER_H_

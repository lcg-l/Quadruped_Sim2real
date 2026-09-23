#ifndef QUADRUPED_FSM_POSE_INTERPOLATOR_H
#define QUADRUPED_FSM_POSE_INTERPOLATOR_H

#include "quadruped_fsm/fsm_types.h"

namespace quadruped_fsm
{

// Deterministic 12-joint smoothstep trajectory.  It has no clock and is safe
// to call from a real-time loop: the caller supplies elapsed time.
class PoseInterpolator
{
public:
    PoseInterpolator() noexcept = default;

    // Starts a trajectory.  Returns false and leaves the previous trajectory
    // untouched when a pose or duration is non-finite.  A zero duration is a
    // valid immediate transition to the target pose.
    bool start(const JointArray& from,
              const JointArray& to,
              double duration_sec) noexcept;

    JointArray sample(double elapsed_sec) const noexcept;
    bool finished(double elapsed_sec) const noexcept;
    bool active() const noexcept { return active_; }
    void cancel() noexcept { active_ = false; }

    const JointArray& from() const noexcept { return from_; }
    const JointArray& to() const noexcept { return to_; }
    double duration() const noexcept { return duration_sec_; }

private:
    static bool finitePose(const JointArray& pose) noexcept;

    JointArray from_{};
    JointArray to_{};
    double duration_sec_{0.0};
    bool active_{false};
};

}  // namespace quadruped_fsm

#endif  // QUADRUPED_FSM_POSE_INTERPOLATOR_H

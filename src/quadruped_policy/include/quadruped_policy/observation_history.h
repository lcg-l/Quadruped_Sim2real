#ifndef QUADRUPED_POLICY_OBSERVATION_HISTORY_H_
#define QUADRUPED_POLICY_OBSERVATION_HISTORY_H_

#include <array>

#include "quadruped_policy/policy_profile.h"
#include "quadruped_policy/policy_types.h"

namespace quadruped_policy
{

// Fixed-size, allocation-free history for the actor input. Internally index
// zero is always the newest frame. The exported model boundary order is
// selected explicitly from the validated PolicyProfile.
class ObservationHistory
{
public:
    ObservationHistory() = default;

    void reset(const ObservationFrame& first_frame) noexcept;
    void clear() noexcept;

    // A push before reset is treated as a reset.  This makes startup robust
    // while preserving the required first-frame replication behavior.
    void push(const ObservationFrame& frame) noexcept;

    bool initialized() const noexcept { return initialized_; }

    PolicyInput flatten(HistoryOrder order) const;
    PolicyInput currentFirst() const;
    PolicyInput oldestFirst() const;

    std::array<ObservationFrame, kHistoryLength> framesCurrentFirst() const;

private:
    std::array<ObservationFrame, kHistoryLength> frames_{};
    bool initialized_{false};
};

}  // namespace quadruped_policy

#endif  // QUADRUPED_POLICY_OBSERVATION_HISTORY_H_

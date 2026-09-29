#ifndef QUADRUPED_POLICY_POLICY_TYPES_H_
#define QUADRUPED_POLICY_POLICY_TYPES_H_

#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

namespace quadruped_policy
{

// These dimensions are part of the deployed RI-4438 HIM model contract.
constexpr std::size_t kNumJoints = 12;
constexpr std::size_t kNumActions = kNumJoints;
constexpr std::size_t kSingleObservationSize = 47;
constexpr std::size_t kHistoryLength = 6;
constexpr std::size_t kPolicyInputSize = kSingleObservationSize * kHistoryLength;
constexpr std::size_t kActionSize = kNumActions;

static_assert(kSingleObservationSize == 47, "RI-4438 frame contract changed");
static_assert(kPolicyInputSize == 282, "RI-4438 history contract changed");
static_assert(kActionSize == 12, "RI-4438 action contract changed");

constexpr float kPhasePeriodSeconds = 0.6F;
constexpr float kMovingCommandThreshold = 0.1F;

using Vec3 = std::array<float, 3>;
using JointArray = std::array<float, kNumJoints>;
using Action = std::array<float, kActionSize>;
using ObservationFrame = std::array<float, kSingleObservationSize>;
using PolicyInput = std::array<float, kPolicyInputSize>;

// The order is the order used by the training asset and by the motor config.
constexpr JointArray kDefaultJointPosition = {
    0.0F, 0.9F, -1.8F,
    0.0F, 0.9F, -1.8F,
    0.0F, 0.9F, -1.8F,
    0.0F, 0.9F, -1.8F,
};

// HIM uses a smaller action range for hip joints.  This is deliberately kept
// in the policy package so the deployment adapter cannot accidentally fall
// back to one scalar scale for all twelve joints.
constexpr Action kActionScale = {
    0.125F, 0.5F, 0.5F,
    0.125F, 0.5F, 0.5F,
    0.125F, 0.5F, 0.5F,
    0.125F, 0.5F, 0.5F,
};

constexpr char kExpectedInputName[] = "obs_history";
constexpr char kExpectedOutputName[] = "actions";

template <typename T, std::size_t N>
inline bool allFinite(const std::array<T, N>& values) noexcept
{
    for (const T value : values) {
        if (!std::isfinite(static_cast<double>(value))) {
            return false;
        }
    }
    return true;
}

struct ObservationInput
{
    Vec3 base_angular_velocity{};
    Vec3 projected_gravity{};
    Vec3 command{};
    JointArray joint_position{};
    JointArray joint_velocity{};
    Action last_action{};

    // Elapsed policy time, in seconds, measured from the current RL context.
    // It is intentionally supplied by the caller: the builder has no wall
    // clock and therefore remains deterministic in tests and replay tools.
    double policy_time{0.0};
};

enum class TensorType : std::uint8_t
{
    Unknown = 0,
    Float32,
    Float16,
    Int8,
    UInt8,
    Int16,
    UInt16,
    Int32,
    UInt32,
    Int64,
    Boolean,
};

struct TensorInfo
{
    std::string name;
    TensorType type{TensorType::Unknown};
    std::vector<std::uint32_t> dimensions;
    std::uint32_t element_count{0};
    std::uint32_t byte_size{0};
};

struct ModelTensorContract
{
    std::uint32_t input_count{0};
    std::uint32_t output_count{0};
    TensorInfo input;
    TensorInfo output;
};

inline JointArray actionToJointPosition(const Action& action,
                                        const JointArray& default_position,
                                        const Action& action_scale) noexcept
{
    JointArray target = default_position;
    for (std::size_t i = 0; i < kNumActions; ++i) {
        target[i] += action[i] * action_scale[i];
    }
    return target;
}

// Kept for source compatibility with standalone users. Production deployment
// calls the overload above with values from its validated PolicyProfile.
inline JointArray actionToJointPosition(const Action& action) noexcept
{
    return actionToJointPosition(action, kDefaultJointPosition, kActionScale);
}

}  // namespace quadruped_policy

#endif  // QUADRUPED_POLICY_POLICY_TYPES_H_

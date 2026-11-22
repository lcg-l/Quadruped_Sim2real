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

// 这些维度属于已部署 RI-4530/RI-5036 策略的公共接口约定。
constexpr std::size_t kNumJoints = 12;
constexpr std::size_t kNumActions = kNumJoints;
constexpr std::size_t kSingleObservationSize = 47;
constexpr std::size_t kActionSize = kNumActions;
constexpr std::size_t kHandstandFrameSize = 53;
constexpr std::size_t kHandstandHistoryLength = 6;
constexpr std::size_t kHandstandInputSize = kHandstandFrameSize * kHandstandHistoryLength;
constexpr unsigned kHandstandPolicyHz = 50;
constexpr float kHandstandPhasePeriodSeconds = 0.5F;

static_assert(kSingleObservationSize == 47, "RI-4530 frame contract changed");
static_assert(kActionSize == 12, "RI-4530 action contract changed");

constexpr float kPhasePeriodSeconds = 0.6F;
constexpr float kMovingCommandThreshold = 0.1F;

using Vec3 = std::array<float, 3>;
using JointArray = std::array<float, kNumJoints>;
using Action = std::array<float, kActionSize>;
using ObservationFrame = std::array<float, kSingleObservationSize>;
using PolicyInput = std::vector<float>;

// 顺序与训练资源和电机配置一致。
constexpr JointArray kDefaultJointPosition = {
    0.0F, 0.9F, -1.8F,
    0.0F, 0.9F, -1.8F,
    0.0F, 0.9F, -1.8F,
    0.0F, 0.9F, -1.8F,
};
constexpr Action kDefaultActionScale = {
    0.25F, 0.5F, 0.5F,
    0.25F, 0.5F, 0.5F,
    0.25F, 0.5F, 0.5F,
    0.25F, 0.5F, 0.5F,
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

inline bool allFinite(const PolicyInput& values) noexcept
{
    for (const float value : values) {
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

    // 自当前 RL 上下文开始经过的策略时间，单位为秒，由调用者提供。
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

}  // 命名空间结束：quadruped_policy

#endif  // 头文件保护结束：QUADRUPED_POLICY_POLICY_TYPES_H_。

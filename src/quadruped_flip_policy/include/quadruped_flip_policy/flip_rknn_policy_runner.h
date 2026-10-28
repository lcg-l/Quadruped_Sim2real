#ifndef QUADRUPED_FLIP_POLICY_FLIP_RKNN_POLICY_RUNNER_H_
#define QUADRUPED_FLIP_POLICY_FLIP_RKNN_POLICY_RUNNER_H_

#include <array>
#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

namespace quadruped_flip_policy
{

constexpr std::size_t kJointCount = 12U;
constexpr std::size_t kObservationSize = 69U;
constexpr std::size_t kActionSize = 12U;
constexpr std::size_t kReferenceFrameCount = 131U;

using JointArray = std::array<float, kJointCount>;
using Action = std::array<float, kActionSize>;
using Quaternion = std::array<float, 4U>;  // w, x, y, z.

struct ReferenceFrame
{
    std::uint32_t frame{0U};
    float time{0.0F};
    JointArray joint_position{};
    JointArray joint_velocity{};
    Quaternion body_quaternion{};
};

struct Observation
{
    JointArray joint_position{};
    JointArray joint_velocity{};
    std::array<float, 3U> angular_velocity{};
    std::array<float, 9U> actual_rotation{};  // Row-major, body to world.
};

struct StepResult
{
    JointArray target{};
    Action action{};
    std::uint32_t frame{0U};
    bool finished{false};
};

class FlipRknnPolicyRunner
{
public:
    FlipRknnPolicyRunner();
    ~FlipRknnPolicyRunner();

    FlipRknnPolicyRunner(const FlipRknnPolicyRunner&) = delete;
    FlipRknnPolicyRunner& operator=(const FlipRknnPolicyRunner&) = delete;

    bool load(const std::string& model_path, const std::string& reference_csv,
              const JointArray& default_position, const Action& action_scale,
              float kp, float kd, float torque_limit,
              std::string* error = nullptr);
    bool ready() const noexcept { return ready_; }
    bool step(const Observation& observation, StepResult& result,
              std::string* error = nullptr);
    void reset() noexcept;
    std::uint32_t frame() const noexcept { return frame_; }
    const std::string& modelSha256() const noexcept { return model_sha256_; }

private:
    bool loadReference(const std::string& path, std::string* error);
    bool infer(const std::array<float, kObservationSize>& observation,
               Action& action, std::string* error);

    bool ready_{false};
    std::vector<ReferenceFrame> reference_;
    JointArray default_position_{};
    Action action_scale_{};
    Action last_action_{};
    float kp_{32.5065F};
    float kd_{2.0694F};
    float torque_limit_{10.0F};
    std::uint32_t frame_{0U};
    std::string model_sha256_;
    void* context_{nullptr};
    std::vector<std::uint8_t> model_data_;
};

}  // namespace quadruped_flip_policy

#endif  // QUADRUPED_FLIP_POLICY_FLIP_RKNN_POLICY_RUNNER_H_

#ifndef QUADRUPED_FLIP_POLICY_FLIP_RKNN_POLICY_RUNNER_H_
#define QUADRUPED_FLIP_POLICY_FLIP_RKNN_POLICY_RUNNER_H_

#include <array>
#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>
#include <memory>

namespace quadruped_flip_policy
{

constexpr std::size_t kJointCount = 12U;
constexpr std::size_t kObservationSize = 69U;
constexpr std::size_t kActionSize = 12U;

using JointArray = std::array<float, kJointCount>;
using Action = std::array<float, kActionSize>;
using Quaternion = std::array<float, 4U>;  // w, x, y, z.

enum class FlipDirection : std::size_t { BACK = 0U, FRONT = 1U, LEFT = 2U, RIGHT = 3U };
constexpr std::size_t kFlipDirectionCount = 4U;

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
              const std::string& config_path,
              const JointArray& default_position,
              const Action& action_scale,
              std::string* error = nullptr);
    bool ready() const noexcept { return ready_; }
    bool step(const Observation& observation, StepResult& result,
              std::string* error = nullptr);
    void reset() noexcept;
    std::uint32_t frame() const noexcept { return frame_; }
    const JointArray& defaultPosition() const noexcept { return default_position_; }
    const Action& actionScale() const noexcept { return action_scale_; }
    float kp() const noexcept { return kp_; }
    float kd() const noexcept { return kd_; }
    float torqueLimit() const noexcept { return torque_limit_; }
    float policyHz() const noexcept { return policy_hz_; }

    // The assembled network input is exposed for deployment diagnostics. It is
    // exactly the tensor passed to RKNN, not a reconstructed approximation.
    const std::array<float, kObservationSize>& lastInput() const noexcept
    {
        return last_input_;
    }
    const ReferenceFrame& referenceFrame(std::uint32_t frame) const
    {
        return reference_.at(frame);
    }

private:
    bool loadReference(const std::string& path, std::string* error);
    bool loadContract(const std::string& config_path,
                      const std::string& model_path,
                      const std::string& reference_csv,
                      const JointArray& default_position,
                      const Action& action_scale,
                      std::string* error);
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
    float policy_hz_{50.0F};
    float frame_dt_seconds_{0.02F};
    std::uint32_t frame_{0U};
    bool yaw_offset_initialized_{false};
    float yaw_offset_{0.0F};
    std::array<float, kObservationSize> last_input_{};
    void* context_{nullptr};
    std::vector<std::uint8_t> model_data_;
};

class FlipRknnPolicyBank
{
public:
    FlipRknnPolicyBank();
    ~FlipRknnPolicyBank() = default;

    FlipRknnPolicyBank(const FlipRknnPolicyBank&) = delete;
    FlipRknnPolicyBank& operator=(const FlipRknnPolicyBank&) = delete;

    // Loads each direction independently. Missing or invalid artifacts are
    // reported in warnings and do not prevent other directions from loading.
    void loadDirectory(const std::string& directory,
                       const std::string& config_path,
                       const JointArray& default_position,
                       const Action& action_scale,
                       std::vector<std::string>* warnings = nullptr);
    bool available(FlipDirection direction) const noexcept;
    FlipRknnPolicyRunner* runner(FlipDirection direction) noexcept;
    const FlipRknnPolicyRunner* runner(FlipDirection direction) const noexcept;
    bool step(FlipDirection direction, const Observation& observation,
              StepResult& result, std::string* error = nullptr);
    void reset(FlipDirection direction) noexcept;
    float policyHz() const noexcept;

private:
    std::array<std::unique_ptr<FlipRknnPolicyRunner>, kFlipDirectionCount> runners_{};
};

}  // namespace quadruped_flip_policy

#endif  // QUADRUPED_FLIP_POLICY_FLIP_RKNN_POLICY_RUNNER_H_

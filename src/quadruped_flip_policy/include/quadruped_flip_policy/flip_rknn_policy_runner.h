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

    /**
     * @brief	加载 Flip ONNX 或 RKNN 模型和共享控制参数。
     * @param[in]	model_path Tracking ONNX 或 RKNN 路径。
     * @param[in]	reference_csv RKNN 配套参考轨迹；ONNX 后端可为空。
     * @param[in]	config_path Flip 策略时序与张量契约路径。
     * @param[in]	default_position 通用配置中的默认关节位置。
     * @param[in]	action_scale 通用配置中的动作缩放。
     * @param[in]	torque_limit 共享安全配置中的力矩上限，单位 Nm。
     * @param[out]	error 加载失败时的错误信息。
     * @return	成功加载时返回 true，否则返回 false。
     */
    bool load(const std::string& model_path, const std::string& reference_csv,
              const std::string& config_path,
              const JointArray& default_position,
              const Action& action_scale,
              float torque_limit,
              std::string* error = nullptr);
    bool ready() const noexcept { return ready_; }
    bool step(const Observation& observation, StepResult& result,
              std::string* error = nullptr);
    void reset() noexcept;
    std::uint32_t frame() const noexcept { return frame_; }
    const JointArray& defaultPosition() const noexcept { return default_position_; }
    const Action& actionScale() const noexcept { return action_scale_; }
    float torqueLimit() const noexcept { return torque_limit_; }
    float policyHz() const noexcept { return policy_hz_; }

    /**
     * @brief	获取配置的空翻执行轨迹时长。
     * @return	执行帧数乘以策略步长，单位秒；未就绪时为 0。
     */
    double referenceDurationSeconds() const noexcept;

    /**
     * @brief	查询当前是否使用 ONNX CPU 后端。
     * @return	仅 ONNX 策略已加载时返回 true。
     */
    bool usesOnnx() const noexcept;

    // 部署诊断直接读取传给模型的实际观测。
    const std::array<float, kObservationSize>& lastInput() const noexcept
    {
        return last_input_;
    }
    const ReferenceFrame& referenceFrame(std::uint32_t frame) const
    {
        return reference_.at(frame);
    }

private:
    struct OnnxBackend;
    bool loadOnnx(const std::string& path, std::string* error);
    bool loadReference(const std::string& path, std::string* error);
    bool loadContract(const std::string& config_path,
                      const std::string& model_path,
                      const std::string& reference_csv,
                      const JointArray& default_position,
                      const Action& action_scale,
                      float torque_limit,
                      std::string* error);
    bool infer(const std::array<float, kObservationSize>& observation,
               Action& action, std::string* error);

    bool ready_{false};
    std::vector<ReferenceFrame> reference_;
    JointArray default_position_{};
    Action action_scale_{};
    Action last_action_{};
    float torque_limit_{0.0F};
    float policy_hz_{50.0F};
    double frame_dt_seconds_{0.02};
    std::uint32_t frame_count_{0U};
    std::uint32_t frame_{0U};
    bool yaw_offset_initialized_{false};
    float yaw_offset_{0.0F};
    std::array<float, kObservationSize> last_input_{};
    void* context_{nullptr};
    std::vector<std::uint8_t> model_data_;
    std::unique_ptr<OnnxBackend> onnx_;
};

class FlipRknnPolicyBank
{
public:
    FlipRknnPolicyBank();
    ~FlipRknnPolicyBank() = default;

    FlipRknnPolicyBank(const FlipRknnPolicyBank&) = delete;
    FlipRknnPolicyBank& operator=(const FlipRknnPolicyBank&) = delete;

    /**
     * @brief	按方向加载可用的 Flip 策略工件。
     * @param[in]	directory Flip 模型与轨迹目录。
     * @param[in]	config_path Flip 策略时序与张量契约路径。
     * @param[in]	backend 推理后端，cpu 选择 ONNX，npu 选择 RKNN。
     * @param[in]	default_position 通用配置中的默认关节位置。
     * @param[in]	action_scale 通用配置中的动作缩放。
     * @param[in]	torque_limit 共享安全配置中的力矩上限，单位 Nm。
     * @param[out]	warnings 各方向加载失败的诊断信息，可为空指针。
     * @details	配置中的模型文件名由当前构建启用的后端选择。
     * @return	无返回值。
     */
    void loadDirectory(const std::string& directory,
                       const std::string& config_path,
                       const std::string& backend,
                       const JointArray& default_position,
                       const Action& action_scale,
                       float torque_limit,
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

#ifndef QUADRUPED_POLICY_VISION_POLICY_RUNNER_H_
#define QUADRUPED_POLICY_VISION_POLICY_RUNNER_H_

#include <array>
#include <memory>
#include <string>
#include <vector>

#include "quadruped_policy/policy_types.h"

namespace quadruped_policy
{

constexpr std::size_t kVisionObservationSize = 45U;
constexpr std::size_t kVisionHistoryLength = 10U;
constexpr std::size_t kVisionHistorySize =
    kVisionObservationSize * kVisionHistoryLength;
constexpr std::size_t kVisionDepthFrames = 2U;
constexpr std::size_t kVisionDepthHeight = 23U;
constexpr std::size_t kVisionDepthWidth = 44U;
constexpr std::size_t kVisionDepthSize =
    kVisionDepthFrames * kVisionDepthHeight * kVisionDepthWidth;

using VisionObservationFrame = std::array<float, kVisionObservationSize>;
using VisionHistoryInput = std::array<float, kVisionHistorySize>;
using VisionDepthInput = std::array<float, kVisionDepthSize>;

struct VisionPolicyTelemetry
{
    std::array<float, 2U> raw_gate{};
    std::array<float, 2U> gate_open{};
    float log_var_mean{0.0F};
};

class VisionObservationHistory
{
public:
    /**
     * @brief	清空视觉策略的本体观测历史。
     * @return	none
     */
    void clear() noexcept;

    /**
     * @brief	压入一帧观测，首帧会复制填满十帧历史。
     * @param[in]	frame 当前 45 维本体观测。
     * @return	none
     */
    void push(const VisionObservationFrame& frame) noexcept;

    /**
     * @brief	按最旧帧优先顺序展开视觉策略历史。
     * @return	450 维本体观测历史。
     */
    VisionHistoryInput oldestFirst() const noexcept;

    /**
     * @brief	检查观测历史是否已由首帧初始化。
     * @retval	true 历史已初始化。
     * @retval	false 尚未压入观测帧。
     */
    bool initialized() const noexcept { return initialized_; }

private:
    std::array<VisionObservationFrame, kVisionHistoryLength> frames_{};
    bool initialized_{false};
};

/**
 * @brief	构造视觉策略单帧本体观测。
 * @param[in]	input 与当前控制时刻同步的机器人观测。
 * @param[in]	default_joint_position 策略标称关节角。
 * @param[out]	frame 输出的 45 维观测帧。
 * @param[out]	error 可选错误说明。
 * @retval	true 输入有效且构造成功。
 * @retval	false 输入包含非有限值。
 */
bool buildVisionObservationFrame(const ObservationInput& input,
                                 const JointArray& default_joint_position,
                                 VisionObservationFrame& frame,
                                 std::string* error = nullptr) noexcept;

class VisionPolicyRunner
{
public:
    VisionPolicyRunner();
    ~VisionPolicyRunner();
    VisionPolicyRunner(const VisionPolicyRunner&) = delete;
    VisionPolicyRunner& operator=(const VisionPolicyRunner&) = delete;
    VisionPolicyRunner(VisionPolicyRunner&&) noexcept;
    VisionPolicyRunner& operator=(VisionPolicyRunner&&) noexcept;

    /**
     * @brief	加载并校验 PROOF 深度视觉 ONNX 或 RKNN 策略。
     * @param[in]	model_path 合并版五输入 ONNX 或 RKNN 路径。
     * @param[in]	metadata_path 导出 policy.json 路径。
     * @param[in]	backend 视觉推理后端，Orin 使用 gpu，RK3588 使用 npu。
     * @param[in]	expected_source_robot 元数据中要求的训练机器人名称。
     * @param[in]	joint_names 部署侧关节顺序。
     * @param[in]	default_joint_position 部署侧默认关节角。
     * @param[in]	action_scale 部署侧动作缩放。
     * @param[out]	error 可选错误说明。
     * @retval	true 模型、元数据与部署合同一致。
     * @retval	false 模型不可用或合同不一致。
     */
    bool load(const std::string& model_path,
              const std::string& metadata_path,
              const std::string& backend,
              const std::string& expected_source_robot,
              const std::array<std::string, kNumJoints>& joint_names,
              const JointArray& default_joint_position,
              const Action& action_scale,
              std::string* error = nullptr);

    /**
     * @brief	清空视觉策略 RSSM 与迟滞门状态。
     * @return	none
     */
    void reset() noexcept;

    /**
     * @brief	执行一次 50 Hz 视觉策略推理并更新循环状态。
     * @param[in]	observation_history 450 维本体历史。
     * @param[in]	depth_image 两帧 23x44 归一化平面深度。
     * @param[out]	action 12 维未缩放动作。
     * @param[out]	telemetry 可选门控遥测。
     * @param[out]	error 可选错误说明。
     * @retval	true 推理成功且输出有限。
     * @retval	false runner 未就绪或推理失败。
     */
    bool tryInfer(const VisionHistoryInput& observation_history,
                  const VisionDepthInput& depth_image,
                  Action& action,
                  VisionPolicyTelemetry* telemetry = nullptr,
                  std::string* error = nullptr);

    /**
     * @brief	检查视觉策略 runner 是否已加载。
     * @retval	true runner 可执行推理。
     * @retval	false runner 尚未就绪。
     */
    bool ready() const noexcept;

private:
    class Impl;
    std::unique_ptr<Impl> impl_;
};

}  // namespace quadruped_policy

#endif  // QUADRUPED_POLICY_VISION_POLICY_RUNNER_H_

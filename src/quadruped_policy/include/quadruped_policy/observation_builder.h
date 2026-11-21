#ifndef QUADRUPED_POLICY_OBSERVATION_BUILDER_H_
#define QUADRUPED_POLICY_OBSERVATION_BUILDER_H_

#include <string>

#include "quadruped_policy/policy_types.h"

namespace quadruped_policy
{

// 严格按照 RI-4530/RI-5036 HIM 环境合同构造策略观测帧。此类不归一化、不裁剪，也不添加训练噪声；导出的 ONNX 图自带观测归一化。
class ObservationBuilder
{
public:
    enum class Layout : unsigned char
    {
        Him,
        SuperMimic,
    };

    explicit ObservationBuilder(
        float phase_period_seconds = kPhasePeriodSeconds,
        float moving_command_threshold = kMovingCommandThreshold,
        JointArray default_joint_position = kDefaultJointPosition,
        Layout layout = Layout::Him);

    ObservationFrame build(const ObservationInput& input) const;

    // 运行时安全门控使用的安全接口。拒绝非有限输入和无效策略时间，不修改有效值。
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
    Layout layout_;
};

}  // 命名空间结束：quadruped_policy

#endif  // 头文件保护结束：QUADRUPED_POLICY_OBSERVATION_BUILDER_H_。

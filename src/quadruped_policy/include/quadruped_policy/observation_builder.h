#ifndef QUADRUPED_POLICY_OBSERVATION_BUILDER_H_
#define QUADRUPED_POLICY_OBSERVATION_BUILDER_H_

#include <string>

#include "quadruped_policy/policy_types.h"

namespace quadruped_policy
{

// 严格按照 RI-4530 SuperMimic 环境合同构造策略观测帧。此类不归一化、不裁剪，也不添加训练噪声；转换后的 RKNN 图包含观测归一化。
class ObservationBuilder
{
public:
    /**
     * @brief	创建 SuperMimic 单帧观测构造器。
     * @param[in]	phase_period_seconds 相位周期，单位为秒。
     * @param[in]	moving_command_threshold 启用相位的移动指令阈值。
     * @param[in]	default_joint_position 计算相对关节角使用的标称姿态。
     * @param[in]	phase_always_active 是否忽略移动指令并持续推进相位。
     * @return	构造完成的观测构造器。
     */
    explicit ObservationBuilder(
        float phase_period_seconds = kPhasePeriodSeconds,
        float moving_command_threshold = kMovingCommandThreshold,
        JointArray default_joint_position = kDefaultJointPosition,
        bool phase_always_active = false);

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
    bool phase_always_active_{false};
};

}  // 命名空间结束：quadruped_policy

#endif  // 头文件保护结束：QUADRUPED_POLICY_OBSERVATION_BUILDER_H_。

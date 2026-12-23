#ifndef QUADRUPED_DEPLOY_COMMAND_LIMITER_H_
#define QUADRUPED_DEPLOY_COMMAND_LIMITER_H_

#include <array>
#include <cstddef>
#include <string>

namespace quadruped_deploy
{

constexpr std::size_t kCommandJointCount = 12U;
using CommandAction = std::array<float, kCommandJointCount>;
using CommandJointArray = std::array<double, kCommandJointCount>;

struct PolicyCommandLimits
{
    double policy_period_seconds{0.02};
    double max_action_magnitude{2.0};
    double max_action_rate_per_second{10.0};
    double max_target_rate_rad_per_second{4.0};
    double joint_limit_margin_rad{0.02};
    bool reference_project_compatibility{false};
    CommandJointArray joint_lower{};
    CommandJointArray joint_upper{};
};

// 分别在策略动作域和物理关节域限制指令变化率。limited_action 根据实际发送目标反算，使下一次观测的 last_action 保持训练时的语义。
bool limitPolicyCommand(const CommandAction& raw_action,
                        const CommandAction& previous_action,
                        const CommandJointArray& previous_target,
                        const CommandJointArray& default_position,
                        const CommandJointArray& action_scale,
                        const PolicyCommandLimits& limits,
                        CommandAction& limited_action,
                        CommandJointArray& limited_target,
                        std::string* error = nullptr) noexcept;

/**
 * @brief	将原始策略动作转换为关节目标，不施加动作或关节位置截断
 * @param[in]	raw_action 策略原始动作
 * @param[in]	default_position 策略默认关节位置
 * @param[in]	action_scale 策略动作缩放
 * @param[out]	action 未截断的动作副本
 * @param[out]	target 未截断的关节目标
 * @param[out]	error 失败时写入错误信息，可为空
 * @return	输入和转换结果均为有限值时返回 true，否则返回 false
 */
bool buildUnclippedPolicyCommand(const CommandAction& raw_action,
                                 const CommandJointArray& default_position,
                                 const CommandJointArray& action_scale,
                                 CommandAction& action,
                                 CommandJointArray& target,
                                 std::string* error = nullptr) noexcept;

bool poseWithinJointLimits(const CommandJointArray& pose,
                           const CommandJointArray& joint_lower,
                           const CommandJointArray& joint_upper,
                           std::string* error = nullptr) noexcept;

bool gainsWithinLimits(const CommandJointArray& kp,
                       const CommandJointArray& kd,
                       double max_kp,
                       double max_kd,
                       std::string* error = nullptr) noexcept;

}  // 命名空间结束：quadruped_deploy

#endif  // 头文件保护结束：QUADRUPED_DEPLOY_COMMAND_LIMITER_H_。

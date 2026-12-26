#ifndef QUADRUPED_POLICY_POLICY_PROFILE_H_
#define QUADRUPED_POLICY_POLICY_PROFILE_H_

#include <array>
#include <cstdint>
#include <string>
#include <vector>

#include "quadruped_policy/policy_types.h"

namespace quadruped_policy
{

// 描述导出模型边界的帧布局。训练观测管理器内部布局可能不同。
enum class HistoryOrder : std::uint8_t
{
    Unknown = 0,
    FrameMajorOldestFirst,
};

const char* historyOrderName(HistoryOrder order) noexcept;

// 运行时管理的策略语义。固定大小 C++ 缓冲区受 policy_types.h 约束；策略契约从策略目录加载，默认姿态和动作缩放由通用硬件配置提供。
struct PolicyProfile
{
    std::uint32_t contract_version{0U};
    std::string policy_name;
    std::string input_name;
    std::string output_name;
    std::vector<std::uint32_t> input_shape;
    std::vector<std::uint32_t> output_shape;
    std::size_t single_observation_size{0U};
    std::size_t history_length{0U};
    std::size_t action_size{0U};
    HistoryOrder history_order{HistoryOrder::Unknown};
    std::vector<std::string> observation_terms;
    std::array<std::string, kNumJoints> joint_order{};
    JointArray default_joint_position{};
    Action action_scale{};
    float vel_x_min{-1.0F};
    float vel_x_max{1.0F};
    float vel_y_min{-1.0F};
    float vel_y_max{1.0F};
    float ang_min{-1.0F};
    float ang_max{1.0F};
    float phase_period_seconds{0.0F};
    float moving_command_threshold{0.0F};
    bool phase_always_active{false};
    float return_duration_seconds{0.0F};
    float return_hold_seconds{0.0F};

    bool validate(std::string* error = nullptr) const;

    // 加载 policy/<name>/config.yaml 使用的小型、无额外依赖 YAML 子集。必需字段可使用行内列表或块序列。忽略未知顶层字段，以允许策略携带本适配器不使用的训练和部署设置。
    static bool load(const std::string& path,
                     const std::string& expected_policy_name,
                     PolicyProfile& profile,
                     std::string* error = nullptr);
};

}  // 命名空间结束：quadruped_policy

#endif  // 头文件保护结束：QUADRUPED_POLICY_POLICY_PROFILE_H_。

#ifndef QUADRUPED_POLICY_POLICY_PROFILE_H_
#define QUADRUPED_POLICY_POLICY_PROFILE_H_

#include <array>
#include <cstdint>
#include <string>
#include <vector>

#include "quadruped_policy/policy_types.h"

namespace quadruped_policy
{

// Describes the frame layout presented at the exported model boundary.  The
// training observation manager may use a different internal layout; the
// exported HIM ONNX wrapper consumes frame-major history, current frame first.
enum class HistoryOrder : std::uint8_t
{
    Unknown = 0,
    FrameMajorCurrentFirst,
    FrameMajorOldestFirst,
};

const char* historyOrderName(HistoryOrder order) noexcept;

// Runtime-owned policy semantics.  The fixed-size C++ buffers remain bounded
// by policy_types.h, while every model-specific value is loaded from the
// selected policy directory and validated before hardware initialization.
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
    float phase_period_seconds{0.0F};
    float moving_command_threshold{0.0F};

    bool validate(std::string* error = nullptr) const;

    // Loads the deliberately small, dependency-free YAML subset used by
    // policy/<name>/config.yaml.  Required fields may use inline lists or YAML
    // block sequences.  Unknown top-level fields are ignored so a policy can
    // carry training/deployment settings that this adapter does not consume.
    static bool load(const std::string& path,
                     const std::string& expected_policy_name,
                     PolicyProfile& profile,
                     std::string* error = nullptr);
};

}  // namespace quadruped_policy

#endif  // QUADRUPED_POLICY_POLICY_PROFILE_H_

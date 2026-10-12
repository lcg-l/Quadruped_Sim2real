#pragma once

#include <rclcpp/rclcpp.hpp>
#include <algorithm>
#include <type_traits>
#include <limits>
#include <stdexcept>
#include <vector>

namespace quadruped_common {
// Keep the shared hardware YAML independent of ROS. ROS 2 node parameters use dots.
inline std::string parameter_name(std::string name) {
    std::replace(name.begin(), name.end(), '/', '.');
    return name;
}
inline rclcpp::Clock& steady_clock() {
    static rclcpp::Clock clock(RCL_STEADY_TIME);
    return clock;
}
// Hardware timestamps and watchdogs must never depend on /clock or use_sim_time.
inline rclcpp::Time system_now() {
    static rclcpp::Clock clock(RCL_SYSTEM_TIME);
    return clock.now();
}
inline bool has_param(const rclcpp::Node::SharedPtr& node, const std::string& name) {
    const auto key = parameter_name(name);
    const auto& overrides = node->get_node_parameters_interface()->get_parameter_overrides();
    return node->has_parameter(key) || overrides.count(key) != 0;
}
template<class T>
bool get_param(const rclcpp::Node::SharedPtr& node, const std::string& name, T& value) {
    const auto key = parameter_name(name);
    if (!node->has_parameter(key)) {
        const auto& overrides = node->get_node_parameters_interface()->get_parameter_overrides();
        const auto it = overrides.find(key);
        if (it == overrides.end()) return false;
        rcl_interfaces::msg::ParameterDescriptor descriptor;
        descriptor.read_only = true;  // Hardware configuration is a startup contract.
        node->declare_parameter(key, it->second, descriptor);
    }
    const auto parameter = node->get_parameter(key);
    if constexpr (std::is_floating_point_v<T>) {
        value = static_cast<T>(parameter.get_type() == rclcpp::ParameterType::PARAMETER_INTEGER
            ? static_cast<double>(parameter.as_int()) : parameter.as_double());
    } else if constexpr (std::is_same_v<T, std::vector<double>>) {
        if (parameter.get_type() == rclcpp::ParameterType::PARAMETER_INTEGER_ARRAY) {
            const auto& integers = parameter.as_integer_array();
            value.assign(integers.begin(), integers.end());
        } else {
            value = parameter.as_double_array();
        }
    } else if constexpr (std::is_same_v<T, int>) {
        const auto integer = parameter.as_int();
        if (integer < std::numeric_limits<int>::min() || integer > std::numeric_limits<int>::max())
            throw std::out_of_range("integer parameter out of range: " + key);
        value = static_cast<int>(integer);
    } else if constexpr (std::is_same_v<T, std::vector<int>>) {
        value.clear();
        for (auto item : parameter.as_integer_array()) {
            if (item < std::numeric_limits<int>::min() || item > std::numeric_limits<int>::max())
                throw std::out_of_range("integer array parameter out of range: " + key);
            value.push_back(static_cast<int>(item));
        }
    } else {
        value = parameter.get_value<T>();
    }
    return true;
}
template<class T>
void param(const rclcpp::Node::SharedPtr& node, const std::string& name,
           T& value, const T& fallback) {
    if (!get_param(node, name, value)) {
        rcl_interfaces::msg::ParameterDescriptor descriptor;
        descriptor.read_only = true;
        value = node->declare_parameter<T>(parameter_name(name), fallback, descriptor);
    }
}
}  // namespace quadruped_common

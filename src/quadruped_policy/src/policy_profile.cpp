#include "quadruped_policy/policy_profile.h"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <fstream>
#include <limits>
#include <sstream>
#include <unordered_map>
#include <unordered_set>
#include <utility>

namespace quadruped_policy
{
namespace
{

constexpr std::uint32_t kSupportedContractVersion = 1U;

const std::array<const char*, 7> kSuperMimicObservationTerms = {
    "base_ang_vel", "projected_gravity", "joint_pos_rel", "joint_vel",
    "last_action", "command", "phase",
};

const std::array<const char*, 8> kPostureObservationTerms = {
    "base_ang_vel", "projected_gravity", "joint_pos_rel", "joint_vel",
    "last_action", "command", "phase", "return_progress",
};

struct RawField
{
    bool seen{false};
    std::string scalar;
    std::vector<std::string> sequence;
};

using RawFields = std::unordered_map<std::string, RawField>;

void setError(std::string* error, const std::string& message)
{
    if (error != nullptr) {
        *error = message;
    }
}

std::string trim(std::string value)
{
    const auto not_space = [](unsigned char character) {
        return !std::isspace(character);
    };
    value.erase(value.begin(),
                std::find_if(value.begin(), value.end(), not_space));
    value.erase(std::find_if(value.rbegin(), value.rend(), not_space).base(),
                value.end());
    return value;
}

std::string stripQuotes(std::string value)
{
    value = trim(std::move(value));
    if (value.size() >= 2U &&
        ((value.front() == '"' && value.back() == '"') ||
         (value.front() == '\'' && value.back() == '\''))) {
        value = value.substr(1U, value.size() - 2U);
    }
    return value;
}

std::string stripComment(const std::string& line)
{
    bool in_single_quotes = false;
    bool in_double_quotes = false;
    for (std::size_t index = 0U; index < line.size(); ++index) {
        const char character = line[index];
        if (character == '\'' && !in_double_quotes) {
            in_single_quotes = !in_single_quotes;
        } else if (character == '"' && !in_single_quotes) {
            in_double_quotes = !in_double_quotes;
        } else if (character == '#' && !in_single_quotes && !in_double_quotes) {
            return line.substr(0U, index);
        }
    }
    return line;
}

const std::unordered_set<std::string>& recognizedFields()
{
    static const std::unordered_set<std::string> fields = {
        "policy_name",
        "contract_version",
        "input_name",
        "output_name",
        "input_shape",
        "output_shape",
        "single_observation_size",
        "history_length",
        "action_size",
        "history_order",
        "observation_terms",
        "joint_order",
        "default_joint_position",
        "action_scale",
        "vel_x_min",
        "vel_x_max",
        "vel_y_min",
        "vel_y_max",
        "ang_min",
        "ang_max",
        "phase_period_seconds",
        "moving_command_threshold",
        "phase_always_active",
        "return_duration_seconds",
        "return_hold_seconds",
    };
    return fields;
}

bool readFields(const std::string& path, RawFields& fields, std::string& error)
{
    std::ifstream stream(path);
    if (!stream) {
        error = "policy config could not be opened: " + path;
        return false;
    }

    std::string active_sequence;
    std::string line;
    std::size_t line_number = 0U;
    while (std::getline(stream, line)) {
        ++line_number;
        line = stripComment(line);
        if (trim(line).empty() || trim(line) == "---" || trim(line) == "...") {
            continue;
        }
        if (line.find('\t') != std::string::npos) {
            error = "policy config uses a tab at line " +
                    std::to_string(line_number);
            return false;
        }

        const std::size_t indentation =
            line.size() - line.substr(line.find_first_not_of(' ')).size();
        const std::string content = trim(line);
        if (indentation > 0U) {
            if (active_sequence.empty()) {
                continue;
            }
            if (content.size() < 2U || content[0] != '-' ||
                !std::isspace(static_cast<unsigned char>(content[1]))) {
                error = "policy config field " + active_sequence +
                        " must be a YAML sequence (line " +
                        std::to_string(line_number) + ")";
                return false;
            }
            const std::string item = stripQuotes(content.substr(2U));
            if (item.empty()) {
                error = "policy config contains an empty sequence value at line " +
                        std::to_string(line_number);
                return false;
            }
            fields[active_sequence].sequence.push_back(item);
            continue;
        }

        active_sequence.clear();
        const std::size_t colon = content.find(':');
        if (colon == std::string::npos) {
            error = "policy config expected key:value at line " +
                    std::to_string(line_number);
            return false;
        }
        const std::string key = trim(content.substr(0U, colon));
        const std::string value = trim(content.substr(colon + 1U));
        if (recognizedFields().count(key) == 0U) {
            continue;
        }

        RawField& field = fields[key];
        if (field.seen) {
            error = "duplicate policy config field: " + key;
            return false;
        }
        field.seen = true;
        field.scalar = value;
        if (value.empty()) {
            active_sequence = key;
        }
    }
    return true;
}

bool requireField(const RawFields& fields,
                  const std::string& key,
                  const RawField*& field,
                  std::string& error)
{
    const auto iterator = fields.find(key);
    if (iterator == fields.end() || !iterator->second.seen) {
        error = "missing policy config field: " + key;
        return false;
    }
    field = &iterator->second;
    return true;
}

bool parseInlineList(const std::string& scalar,
                     std::vector<std::string>& values)
{
    const std::string input = trim(scalar);
    if (input.size() < 2U || input.front() != '[' || input.back() != ']') {
        return false;
    }
    std::stringstream stream(input.substr(1U, input.size() - 2U));
    std::string token;
    values.clear();
    while (std::getline(stream, token, ',')) {
        token = stripQuotes(token);
        if (!token.empty()) {
            values.push_back(token);
        }
    }
    return !values.empty();
}

bool parseList(const RawField& field,
               std::vector<std::string>& values,
               std::string& error,
               const std::string& key)
{
    if (!field.sequence.empty()) {
        if (!field.scalar.empty()) {
            error = "policy config field " + key +
                    " mixes inline and block sequence syntax";
            return false;
        }
        values = field.sequence;
        return true;
    }
    if (!parseInlineList(field.scalar, values)) {
        error = "policy config field " + key + " must be a non-empty list";
        return false;
    }
    return true;
}

bool parseUnsigned(const std::string& value,
                   std::size_t& result,
                   std::string& error,
                   const std::string& key)
{
    const std::string scalar = stripQuotes(value);
    try {
        std::size_t consumed = 0U;
        const unsigned long long parsed = std::stoull(scalar, &consumed);
        if (consumed != scalar.size() ||
            parsed > std::numeric_limits<std::size_t>::max()) {
            throw std::out_of_range("unsigned policy field");
        }
        result = static_cast<std::size_t>(parsed);
        return true;
    } catch (const std::exception&) {
        error = "policy config field " + key + " must be an unsigned integer";
        return false;
    }
}

bool parseFloat(const std::string& value,
                float& result,
                std::string& error,
                const std::string& key)
{
    const std::string scalar = stripQuotes(value);
    try {
        std::size_t consumed = 0U;
        const float parsed = std::stof(scalar, &consumed);
        if (consumed != scalar.size() || !std::isfinite(parsed)) {
            throw std::out_of_range("finite policy field");
        }
        result = parsed;
        return true;
    } catch (const std::exception&) {
        error = "policy config field " + key + " must be a finite number";
        return false;
    }
}

bool parseShape(const RawField& field,
                std::vector<std::uint32_t>& shape,
                std::string& error,
                const std::string& key)
{
    std::vector<std::string> values;
    if (!parseList(field, values, error, key)) {
        return false;
    }
    shape.clear();
    shape.reserve(values.size());
    for (const std::string& value : values) {
        std::size_t parsed = 0U;
        if (!parseUnsigned(value, parsed, error, key) ||
            parsed > std::numeric_limits<std::uint32_t>::max()) {
            error = "policy config field " + key +
                    " contains an invalid dimension";
            return false;
        }
        shape.push_back(static_cast<std::uint32_t>(parsed));
    }
    return true;
}

template <std::size_t N>
bool parseFloatArray(const RawField& field,
                     std::array<float, N>& destination,
                     std::string& error,
                     const std::string& key)
{
    std::vector<std::string> values;
    if (!parseList(field, values, error, key)) {
        return false;
    }
    if (values.size() != N) {
        error = "policy config field " + key + " must contain " +
                std::to_string(N) + " values";
        return false;
    }
    for (std::size_t index = 0U; index < N; ++index) {
        if (!parseFloat(values[index], destination[index], error, key)) {
            return false;
        }
    }
    return true;
}

bool parseBool(const std::string& value, bool& result, std::string& error,
               const std::string& key)
{
    const std::string normalized = stripQuotes(value);
    if (normalized == "true") {
        result = true;
        return true;
    }
    if (normalized == "false") {
        result = false;
        return true;
    }
    error = "policy config field " + key + " must be true or false";
    return false;
}

HistoryOrder parseHistoryOrder(const std::string& value) noexcept
{
    if (value == "frame_major_oldest_first") {
        return HistoryOrder::FrameMajorOldestFirst;
    }
    return HistoryOrder::Unknown;
}

}  // 命名空间结束。

const char* historyOrderName(const HistoryOrder order) noexcept
{
    switch (order) {
        case HistoryOrder::FrameMajorOldestFirst:
            return "frame_major_oldest_first";
        case HistoryOrder::Unknown:
        default:
            return "unknown";
    }
}

bool PolicyProfile::validate(std::string* error) const
{
    if (contract_version != kSupportedContractVersion) {
        setError(error, "unsupported policy contract_version (expected 1)");
        return false;
    }
    if (policy_name.empty() || input_name.empty() || output_name.empty()) {
        setError(error, "policy_name and tensor names must be non-empty");
        return false;
    }
    const bool posture_profile = policy_name == "handstand_supermimic" ||
        policy_name == "inverted_supermimic";
    const std::size_t expected_observation_size = posture_profile
        ? kPostureObservationSize : kSingleObservationSize;
    if (single_observation_size != expected_observation_size ||
        history_length != 5U || action_size != kActionSize ||
        input_shape != std::vector<std::uint32_t>{
                           1U, static_cast<std::uint32_t>(single_observation_size * history_length)} ||
        output_shape != std::vector<std::uint32_t>{
                            1U, static_cast<std::uint32_t>(kActionSize)}) {
        setError(error, "policy dimensions do not match its observation and action contract");
        return false;
    }
    if (history_order != HistoryOrder::FrameMajorOldestFirst) {
        setError(error, "policy history order does not match its observation contract");
        return false;
    }
    const bool observation_terms_match = posture_profile
        ? observation_terms.size() == kPostureObservationTerms.size() &&
              std::equal(observation_terms.begin(), observation_terms.end(),
                         kPostureObservationTerms.begin())
        : observation_terms.size() == kSuperMimicObservationTerms.size() &&
              std::equal(observation_terms.begin(), observation_terms.end(),
                         kSuperMimicObservationTerms.begin());
    if (!observation_terms_match) {
        setError(error, "policy observation_terms do not match its observation contract");
        return false;
    }

    if (!allFinite(default_joint_position) || !allFinite(action_scale)) {
        setError(error, "policy pose/action arrays contain a non-finite value");
        return false;
    }
    for (const float scale : action_scale) {
        if (scale <= 0.0F) {
            setError(error, "action_scale values must be positive");
            return false;
        }
    }
    if (!std::isfinite(vel_x_min) || !std::isfinite(vel_x_max) ||
        !std::isfinite(vel_y_min) || !std::isfinite(vel_y_max) ||
        !std::isfinite(ang_min) || !std::isfinite(ang_max) ||
        vel_x_min > vel_x_max || vel_y_min > vel_y_max || ang_min > ang_max) {
        setError(error, "policy velocity limits are invalid");
        return false;
    }
    if (!std::isfinite(phase_period_seconds) || phase_period_seconds <= 0.0F ||
        !std::isfinite(moving_command_threshold) ||
        moving_command_threshold < 0.0F) {
        setError(error, "invalid phase period or moving command threshold");
        return false;
    }
    if (posture_profile &&
        (!std::isfinite(return_duration_seconds) ||
         return_duration_seconds <= 0.0F ||
         !std::isfinite(return_hold_seconds) || return_hold_seconds < 0.0F)) {
        setError(error, "invalid posture return duration or hold duration");
        return false;
    }
    setError(error, std::string());
    return true;
}

bool PolicyProfile::load(const std::string& path,
                         const std::string& expected_policy_name,
                         PolicyProfile& profile,
                         std::string* error)
{
    if (path.empty()) {
        setError(error, "policy_config_path is empty");
        return false;
    }
    if (expected_policy_name.empty()) {
        setError(error, "policy_name is empty");
        return false;
    }

    RawFields fields;
    std::string parse_error;
    if (!readFields(path, fields, parse_error)) {
        setError(error, parse_error);
        return false;
    }

    PolicyProfile candidate;
    candidate.default_joint_position = kDefaultJointPosition;
    candidate.action_scale = kDefaultActionScale;
    const RawField* field = nullptr;
    auto require = [&](const std::string& key) {
        return requireField(fields, key, field, parse_error);
    };

    if (!require("policy_name")) {
        setError(error, parse_error);
        return false;
    }
    candidate.policy_name = stripQuotes(field->scalar);

    std::size_t unsigned_value = 0U;
    if (!require("contract_version") ||
        !parseUnsigned(field->scalar, unsigned_value, parse_error,
                       "contract_version") ||
        unsigned_value > std::numeric_limits<std::uint32_t>::max()) {
        setError(error, parse_error.empty() ? "invalid contract_version"
                                            : parse_error);
        return false;
    }
    candidate.contract_version = static_cast<std::uint32_t>(unsigned_value);

    if (!require("input_name")) {
        setError(error, parse_error);
        return false;
    }
    candidate.input_name = stripQuotes(field->scalar);
    if (!require("output_name")) {
        setError(error, parse_error);
        return false;
    }
    candidate.output_name = stripQuotes(field->scalar);

    if (!require("input_shape") ||
        !parseShape(*field, candidate.input_shape, parse_error, "input_shape") ||
        !require("output_shape") ||
        !parseShape(*field, candidate.output_shape, parse_error, "output_shape")) {
        setError(error, parse_error);
        return false;
    }

    if (!require("single_observation_size") ||
        !parseUnsigned(field->scalar, candidate.single_observation_size,
                       parse_error, "single_observation_size") ||
        !require("history_length") ||
        !parseUnsigned(field->scalar, candidate.history_length, parse_error,
                       "history_length") ||
        !require("action_size") ||
        !parseUnsigned(field->scalar, candidate.action_size, parse_error,
                       "action_size")) {
        setError(error, parse_error);
        return false;
    }

    if (!require("history_order")) {
        setError(error, parse_error);
        return false;
    }
    candidate.history_order = parseHistoryOrder(stripQuotes(field->scalar));

    if (!require("observation_terms") ||
        !parseList(*field, candidate.observation_terms, parse_error,
                   "observation_terms")) {
        setError(error, parse_error);
        return false;
    }

    const auto joint_order_field = fields.find("joint_order");
    if (joint_order_field != fields.end()) {
        std::vector<std::string> joint_order;
        if (!parseList(joint_order_field->second, joint_order, parse_error,
                       "joint_order")) {
            setError(error, parse_error);
            return false;
        }
        if (joint_order.size() != candidate.joint_order.size()) {
            setError(error, "policy config field joint_order must contain 12 values");
            return false;
        }
        std::copy(joint_order.begin(), joint_order.end(), candidate.joint_order.begin());
    }

    const auto default_position_field = fields.find("default_joint_position");
    if (default_position_field != fields.end() &&
        !parseFloatArray(default_position_field->second,
                         candidate.default_joint_position, parse_error,
                         "default_joint_position")) {
        setError(error, parse_error);
        return false;
    }
    const auto action_scale_field = fields.find("action_scale");
    if (action_scale_field != fields.end() &&
        !parseFloatArray(action_scale_field->second, candidate.action_scale,
                         parse_error, "action_scale")) {
        setError(error, parse_error);
        return false;
    }
    if (!require("vel_x_min") || !parseFloat(field->scalar, candidate.vel_x_min, parse_error, "vel_x_min") ||
        !require("vel_x_max") || !parseFloat(field->scalar, candidate.vel_x_max, parse_error, "vel_x_max") ||
        !require("vel_y_min") || !parseFloat(field->scalar, candidate.vel_y_min, parse_error, "vel_y_min") ||
        !require("vel_y_max") || !parseFloat(field->scalar, candidate.vel_y_max, parse_error, "vel_y_max") ||
        !require("ang_min") || !parseFloat(field->scalar, candidate.ang_min, parse_error, "ang_min") ||
        !require("ang_max") || !parseFloat(field->scalar, candidate.ang_max, parse_error, "ang_max")) {
            setError(error, parse_error);
            return false;
    }
    if (!require("phase_period_seconds") ||
        !parseFloat(field->scalar, candidate.phase_period_seconds, parse_error,
                    "phase_period_seconds") ||
        !require("moving_command_threshold") ||
        !parseFloat(field->scalar, candidate.moving_command_threshold,
                    parse_error, "moving_command_threshold")) {
        setError(error, parse_error);
        return false;
    }
    if (!require("phase_always_active") ||
        !parseBool(field->scalar, candidate.phase_always_active, parse_error,
                   "phase_always_active")) {
        setError(error, parse_error);
        return false;
    }

    const auto return_duration_field = fields.find("return_duration_seconds");
    if (return_duration_field != fields.end() &&
        !parseFloat(return_duration_field->second.scalar,
                    candidate.return_duration_seconds, parse_error,
                    "return_duration_seconds")) {
        setError(error, parse_error);
        return false;
    }
    const auto return_hold_field = fields.find("return_hold_seconds");
    if (return_hold_field != fields.end() &&
        !parseFloat(return_hold_field->second.scalar,
                    candidate.return_hold_seconds, parse_error,
                    "return_hold_seconds")) {
        setError(error, parse_error);
        return false;
    }

    if (candidate.policy_name != expected_policy_name) {
        setError(error, "policy config name '" + candidate.policy_name +
                            "' does not match requested policy_name '" +
                            expected_policy_name + "'");
        return false;
    }
    if (!candidate.validate(&parse_error)) {
        setError(error, parse_error);
        return false;
    }

    profile = std::move(candidate);
    setError(error, std::string());
    return true;
}

}  // 命名空间结束：quadruped_policy

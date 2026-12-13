#include "quadruped_flip_policy/flip_rknn_policy_runner.h"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <fstream>
#include <limits>
#include <sstream>
#include <filesystem>
#include <stdexcept>

#include <yaml-cpp/yaml.h>

#if defined(QUADRUPED_FLIP_POLICY_USE_RKNN) && QUADRUPED_FLIP_POLICY_USE_RKNN
#include <rknn_api.h>
#endif

namespace quadruped_flip_policy
{
namespace
{

bool finiteArray(const float* values, const std::size_t count) noexcept
{
    for (std::size_t i = 0U; i < count; ++i) {
        if (!std::isfinite(values[i])) return false;
    }
    return true;
}

std::vector<std::string> splitCsv(const std::string& line)
{
    std::vector<std::string> fields;
    std::stringstream stream(line);
    std::string field;
    while (std::getline(stream, field, ',')) fields.push_back(field);
    return fields;
}

bool parseFloat(const std::string& text, float& value)
{
    try {
        std::size_t consumed = 0U;
        value = std::stof(text, &consumed);
        return consumed == text.size() && std::isfinite(value);
    } catch (...) {
        return false;
    }
}

bool parseUnsigned(const std::string& text, std::uint32_t& value)
{
    try {
        std::size_t consumed = 0U;
        const auto parsed = std::stoul(text, &consumed);
        if (consumed != text.size() || parsed > std::numeric_limits<std::uint32_t>::max()) {
            return false;
        }
        value = static_cast<std::uint32_t>(parsed);
        return true;
    } catch (...) {
        return false;
    }
}

std::array<float, 9U> quaternionToRotation(const Quaternion& q)
{
    const float norm = std::sqrt(q[0] * q[0] + q[1] * q[1] +
                                  q[2] * q[2] + q[3] * q[3]);
    const float w = q[0] / norm;
    const float x = q[1] / norm;
    const float y = q[2] / norm;
    const float z = q[3] / norm;
    return {{1.0F - 2.0F * (y * y + z * z), 2.0F * (x * y - z * w),
             2.0F * (x * z + y * w), 2.0F * (x * y + z * w),
             1.0F - 2.0F * (x * x + z * z), 2.0F * (y * z - x * w),
             2.0F * (x * z - y * w), 2.0F * (y * z + x * w),
             1.0F - 2.0F * (x * x + y * y)}};
}

std::array<float, 9U> multiplyRotation(const std::array<float, 9U>& left,
                                       const std::array<float, 9U>& right)
{
    std::array<float, 9U> result{};
    for (std::size_t row = 0U; row < 3U; ++row) {
        for (std::size_t col = 0U; col < 3U; ++col) {
            for (std::size_t axis = 0U; axis < 3U; ++axis) {
                result[row * 3U + col] +=
                    left[row * 3U + axis] * right[axis * 3U + col];
            }
        }
    }
    return result;
}

std::array<float, 9U> transposeRotation(const std::array<float, 9U>& rotation)
{
    return {{rotation[0U], rotation[3U], rotation[6U],
             rotation[1U], rotation[4U], rotation[7U],
             rotation[2U], rotation[5U], rotation[8U]}};
}

std::array<float, 9U> yawRotation(float yaw)
{
    const float cosine = std::cos(yaw);
    const float sine = std::sin(yaw);
    return {{cosine, -sine, 0.0F,
             sine, cosine, 0.0F,
             0.0F, 0.0F, 1.0F}};
}

}  // namespace

FlipRknnPolicyRunner::FlipRknnPolicyRunner() = default;

FlipRknnPolicyRunner::~FlipRknnPolicyRunner()
{
#if defined(QUADRUPED_FLIP_POLICY_USE_RKNN) && QUADRUPED_FLIP_POLICY_USE_RKNN
    if (context_ != nullptr) rknn_destroy(reinterpret_cast<rknn_context>(context_));
#endif
}

double FlipRknnPolicyRunner::referenceDurationSeconds() const noexcept
{
    return ready_ ? static_cast<double>(reference_.size()) * frame_dt_seconds_ : 0.0;
}

namespace
{
const char* directionName(const FlipDirection direction) noexcept
{
    switch (direction) {
        case FlipDirection::BACK: return "back";
        case FlipDirection::FRONT: return "front";
        case FlipDirection::LEFT: return "left";
        case FlipDirection::RIGHT: return "right";
    }
    return "unknown";
}

std::size_t directionIndex(const FlipDirection direction) noexcept
{
    return static_cast<std::size_t>(direction);
}
}

bool FlipRknnPolicyRunner::loadReference(const std::string& path, std::string* error)
{
    std::ifstream input(path);
    if (!input) {
        if (error) *error = "failed to open flip reference CSV: " + path;
        return false;
    }
    std::string line;
    if (!std::getline(input, line)) {
        if (error) *error = "flip reference CSV is empty";
        return false;
    }
    reference_.clear();
    reference_.reserve(frame_count_);
    while (std::getline(input, line)) {
        if (reference_.size() == frame_count_) break;
        if (line.empty()) continue;
        const auto fields = splitCsv(line);
        if (fields.size() != 30U) {
        if (error) *error = "flip reference row must contain 30 fields";
            return false;
        }
        ReferenceFrame frame{};
        if (!parseUnsigned(fields[0], frame.frame) ||
            !parseFloat(fields[1], frame.time)) {
            if (error) *error = "invalid flip reference frame/time";
            return false;
        }
        for (std::size_t i = 0U; i < kJointCount; ++i) {
            if (!parseFloat(fields[2U + i], frame.joint_position[i]) ||
                !parseFloat(fields[14U + i], frame.joint_velocity[i])) {
                if (error) *error = "invalid flip reference joint value";
                return false;
            }
        }
        for (std::size_t i = 0U; i < 4U; ++i) {
            if (!parseFloat(fields[26U + i], frame.body_quaternion[i])) {
                if (error) *error = "invalid flip reference quaternion";
                return false;
            }
        }
        const float norm = std::sqrt(frame.body_quaternion[0] * frame.body_quaternion[0] +
                                     frame.body_quaternion[1] * frame.body_quaternion[1] +
                                     frame.body_quaternion[2] * frame.body_quaternion[2] +
                                     frame.body_quaternion[3] * frame.body_quaternion[3]);
        if (!std::isfinite(norm) || norm < 1.0e-6F) {
            if (error) *error = "flip reference quaternion has invalid norm";
            return false;
        }
        for (float& value : frame.body_quaternion) value /= norm;
        if (frame.frame != reference_.size()) {
            if (error) *error = "flip reference frame numbers are not contiguous";
            return false;
        }
        const float expected_time = static_cast<float>(frame.frame) * static_cast<float>(frame_dt_seconds_);
        if (std::abs(frame.time - expected_time) > 2.0e-6F) {
            if (error) *error = "flip reference timestamps do not match frame_dt_seconds";
            return false;
        }
        if (reference_.size() < frame_count_) reference_.push_back(frame);
    }
    if (reference_.size() != frame_count_) {
        if (error) *error = "flip reference does not contain the configured frame count";
        return false;
    }
    return true;
}

bool FlipRknnPolicyRunner::load(const std::string& model_path,
                                const std::string& reference_csv,
                                const std::string& config_path,
                                const JointArray& default_position,
                                const Action& action_scale,
                                const float torque_limit,
                                std::string* error)
{
    ready_ = false;
#if defined(QUADRUPED_FLIP_POLICY_USE_RKNN) && QUADRUPED_FLIP_POLICY_USE_RKNN
    if (context_ != nullptr) rknn_destroy(reinterpret_cast<rknn_context>(context_));
#endif
    context_ = nullptr;
    model_data_.clear();
    reference_.clear();
    last_input_.fill(0.0F);
    frame_ = 0U;
    last_action_.fill(0.0F);
    yaw_offset_initialized_ = false;
    yaw_offset_ = 0.0F;
    if (!loadContract(config_path, model_path, reference_csv, default_position,
                      action_scale, torque_limit, error)) return false;
    if (std::filesystem::path(model_path).extension() != ".rknn") {
        if (error) *error = "flip policy requires an .rknn model: " + model_path;
        return false;
    }
    if (!loadReference(reference_csv, error)) return false;

    std::ifstream file(model_path, std::ios::binary | std::ios::ate);
    if (!file || file.tellg() <= 0) {
        if (error) *error = "failed to open flip RKNN model: " + model_path;
        return false;
    }
    const auto size = static_cast<std::size_t>(file.tellg());
    model_data_.resize(size);
    file.seekg(0, std::ios::beg);
    if (!file.read(reinterpret_cast<char*>(model_data_.data()), static_cast<std::streamsize>(size))) {
        if (error) *error = "failed to read flip RKNN model";
        return false;
    }
#if defined(QUADRUPED_FLIP_POLICY_USE_RKNN) && QUADRUPED_FLIP_POLICY_USE_RKNN
    rknn_context context = 0;
    if (rknn_init(&context, model_data_.data(), static_cast<std::uint32_t>(size), 0, nullptr) < 0) {
        if (error) *error = "rknn_init failed for flip model";
        return false;
    }
    rknn_input_output_num io{};
    if (rknn_query(context, RKNN_QUERY_IN_OUT_NUM, &io, sizeof(io)) < 0 ||
        io.n_input != 1U || io.n_output != 1U) {
        rknn_destroy(context);
        if (error) *error = "flip RKNN must expose one input and one output";
        return false;
    }
    rknn_tensor_attr input{}; input.index = 0;
    rknn_tensor_attr output{}; output.index = 0;
    if (rknn_query(context, RKNN_QUERY_INPUT_ATTR, &input, sizeof(input)) < 0 ||
        rknn_query(context, RKNN_QUERY_OUTPUT_ATTR, &output, sizeof(output)) < 0 ||
        input.n_elems != kObservationSize || output.n_elems != kActionSize) {
        rknn_destroy(context);
        if (error) *error = "flip RKNN tensor shapes must be [1,69] -> [1,12]";
        return false;
    }
    context_ = reinterpret_cast<void*>(context);
#else
    if (error) *error = "Flip RKNN backend is disabled in this build";
    return false;
#endif
    ready_ = true;
    return true;
}

bool FlipRknnPolicyRunner::loadContract(const std::string& config_path,
                                        const std::string& model_path,
                                        const std::string&,
                                        const JointArray& default_position,
                                        const Action& action_scale,
                                        const float torque_limit,
                                        std::string* error)
{
    try {
        const YAML::Node config = YAML::LoadFile(config_path);
        const std::string policy_name = config["policy_name"].as<std::string>();
        if (policy_name.rfind("ri4438_", 0U) != 0U ||
            policy_name.find("flip_tracking") == std::string::npos) {
            if (error) *error = "flip config policy_name mismatch";
            return false;
        }
        if (config["input_shape"].as<std::vector<int>>() != std::vector<int>{1, 69} ||
            config["output_shape"].as<std::vector<int>>() != std::vector<int>{1, 12}) {
            if (error) *error = "flip config tensor shape must be [1,69] -> [1,12]";
            return false;
        }
        // The shared config describes the common tensor/timing contract. The
        // selected direction's artifact names are validated by the bank.
        policy_hz_ = config["policy_hz"].as<float>();
        frame_dt_seconds_ = config["frame_dt_seconds"].as<double>();
        if (!std::isfinite(policy_hz_) || policy_hz_ <= 0.0F ||
            !std::isfinite(frame_dt_seconds_) || frame_dt_seconds_ <= 0.0F ||
            config["quaternion_order"].as<std::string>() != "wxyz") {
            if (error) *error = "flip timing/quaternion contract is invalid";
            return false;
        }
        const std::string model_name = std::filesystem::path(model_path).stem().string();
        const std::string direction = model_name.substr(0U, model_name.find("flip"));
        frame_count_ = config["directions"][direction]["frame_count"].as<std::uint32_t>();
        if (frame_count_ == 0U) {
            if (error) *error = "flip frame_count must be positive";
            return false;
        }
        default_position_ = default_position;
        action_scale_ = action_scale;
        if (!finiteArray(default_position_.data(), default_position_.size()) ||
            !finiteArray(action_scale_.data(), action_scale_.size())) {
            if (error) *error = "shared policy pose/action arrays must be finite";
            return false;
        }
        for (const float scale : action_scale_) {
            if (scale <= 0.0F) {
                if (error) *error = "shared action_scale values must be positive";
                return false;
            }
        }
        if (!std::isfinite(torque_limit) || torque_limit <= 0.0F || torque_limit > 10.0F) {
            if (error) *error = "shared flip torque limit must be in (0, 10] Nm";
            return false;
        }
        torque_limit_ = torque_limit;
    } catch (const YAML::Exception& exception) {
        if (error) *error = std::string("failed to load flip config/metadata: ") + exception.what();
        return false;
    }
    return true;
}

bool FlipRknnPolicyRunner::infer(
    const std::array<float, kObservationSize>& observation, Action& action,
    std::string* error)
{
#if defined(QUADRUPED_FLIP_POLICY_USE_RKNN) && QUADRUPED_FLIP_POLICY_USE_RKNN
    rknn_input input{};
    input.index = 0;
    input.buf = const_cast<float*>(observation.data());
    input.size = sizeof(float) * observation.size();
    input.type = RKNN_TENSOR_FLOAT32;
    input.fmt = RKNN_TENSOR_NHWC;
    input.pass_through = 0;
    if (rknn_inputs_set(reinterpret_cast<rknn_context>(context_), 1, &input) < 0 ||
        rknn_run(reinterpret_cast<rknn_context>(context_), nullptr) < 0) {
        if (error) *error = "flip RKNN inference failed";
        return false;
    }
    rknn_output output{};
    output.index = 0;
    output.want_float = 1;
    if (rknn_outputs_get(reinterpret_cast<rknn_context>(context_), 1, &output, nullptr) < 0 ||
        output.buf == nullptr || output.size < sizeof(float) * action.size()) {
        if (error) *error = "flip RKNN output is invalid";
        return false;
    }
    std::memcpy(action.data(), output.buf, sizeof(float) * action.size());
    rknn_outputs_release(reinterpret_cast<rknn_context>(context_), 1, &output);
    return finiteArray(action.data(), action.size());
#else
    (void)observation; (void)action;
    if (error) *error = "Flip RKNN backend is disabled in this build";
    return false;
#endif
}

bool FlipRknnPolicyRunner::step(const Observation& observation, StepResult& result,
                                std::string* error)
{
    if (!ready_ || frame_ >= reference_.size()) {
        if (error) *error = "flip policy runner is not ready or is finished";
        return false;
    }
    const ReferenceFrame& reference = reference_[frame_];
    const auto reference_rotation = quaternionToRotation(reference.body_quaternion);
    // Match tracking/ri_4438's motion_anchor_ori_b contract. Only the fixed
    // initial world-heading offset is removed; the dynamic yaw error remains
    // part of the actor observation throughout the flip.
    const auto actual_transpose = transposeRotation(observation.actual_rotation);
    const auto actual_to_reference = multiplyRotation(
        observation.actual_rotation, transposeRotation(reference_rotation));
    if (!yaw_offset_initialized_) {
        yaw_offset_ = std::atan2(actual_to_reference[3U], actual_to_reference[0U]);
        yaw_offset_initialized_ = true;
    }
    const auto aligned_reference = multiplyRotation(
        yawRotation(yaw_offset_), reference_rotation);
    const auto relative_rotation = multiplyRotation(
        actual_transpose, aligned_reference);
    std::array<float, 6U> orientation{};
    for (std::size_t row = 0U; row < 3U; ++row) {
        for (std::size_t col = 0U; col < 2U; ++col) {
            orientation[row * 2U + col] = relative_rotation[row * 3U + col];
        }
    }
    std::array<float, kObservationSize> input{};
    std::copy(reference.joint_position.begin(), reference.joint_position.end(), input.begin());
    std::copy(reference.joint_velocity.begin(), reference.joint_velocity.end(), input.begin() + 12);
    std::copy(orientation.begin(), orientation.end(), input.begin() + 24);
    std::copy(observation.angular_velocity.begin(), observation.angular_velocity.end(), input.begin() + 30);
    for (std::size_t i = 0U; i < kJointCount; ++i) {
        input[33U + i] = observation.joint_position[i] - default_position_[i];
        input[45U + i] = observation.joint_velocity[i];
        input[57U + i] = last_action_[i];
    }
    if (!finiteArray(input.data(), input.size())) {
        if (error) *error = "flip observation contains non-finite values";
        return false;
    }
    last_input_ = input;
    Action action{};
    if (!infer(input, action, error)) return false;
    result.frame = frame_;
    result.action = action;
    for (std::size_t i = 0U; i < kJointCount; ++i) {
        result.target[i] = default_position_[i] + action_scale_[i] * action[i];
    }
    result.finished = frame_ + 1U >= reference_.size();
    last_action_ = action;
    if (!result.finished) ++frame_;
    return true;
}

void FlipRknnPolicyRunner::reset() noexcept
{
    frame_ = 0U;
    last_action_.fill(0.0F);
    yaw_offset_initialized_ = false;
    yaw_offset_ = 0.0F;
}

FlipRknnPolicyBank::FlipRknnPolicyBank() = default;

void FlipRknnPolicyBank::loadDirectory(const std::string& directory,
                                       const std::string& config_path,
                                       const JointArray& default_position,
                                       const Action& action_scale,
                                       const float torque_limit,
                                       std::vector<std::string>* warnings)
{
    for (auto& value : runners_) value.reset();
    const std::array<FlipDirection, kFlipDirectionCount> directions{{
        FlipDirection::BACK, FlipDirection::FRONT, FlipDirection::LEFT,
        FlipDirection::RIGHT}};
    YAML::Node config;
    try {
        config = YAML::LoadFile(config_path);
    } catch (const std::exception& exception) {
        if (warnings) warnings->push_back("invalid flip backend config " + config_path + ": " + exception.what());
        return;
    }
    for (const FlipDirection direction : directions) {
        const std::string name = directionName(direction);
        const std::filesystem::path root(directory);
        const auto model = root / config["directions"][name]["model"].as<std::string>();
        const auto reference = root / config["directions"][name]["reference"].as<std::string>();
        auto candidate = std::make_unique<FlipRknnPolicyRunner>();
        std::string error;
        if (!candidate->load(model.string(), reference.string(), config_path,
                             default_position, action_scale, torque_limit, &error)) {
            if (warnings != nullptr) {
                warnings->push_back(name + " flip unavailable: " + error);
            }
            continue;
        }
        runners_[directionIndex(direction)] = std::move(candidate);
    }
}

bool FlipRknnPolicyBank::available(const FlipDirection direction) const noexcept
{
    const auto index = directionIndex(direction);
    return index < runners_.size() && runners_[index] != nullptr && runners_[index]->ready();
}

FlipRknnPolicyRunner* FlipRknnPolicyBank::runner(const FlipDirection direction) noexcept
{
    return available(direction) ? runners_[directionIndex(direction)].get() : nullptr;
}

const FlipRknnPolicyRunner* FlipRknnPolicyBank::runner(const FlipDirection direction) const noexcept
{
    return available(direction) ? runners_[directionIndex(direction)].get() : nullptr;
}

bool FlipRknnPolicyBank::step(const FlipDirection direction,
                              const Observation& observation,
                              StepResult& result, std::string* error)
{
    auto* selected = runner(direction);
    if (selected == nullptr) {
        if (error != nullptr) *error = "flip direction is unavailable";
        return false;
    }
    return selected->step(observation, result, error);
}

void FlipRknnPolicyBank::reset(const FlipDirection direction) noexcept
{
    if (auto* selected = runner(direction); selected != nullptr) selected->reset();
}

float FlipRknnPolicyBank::policyHz() const noexcept
{
    for (const auto& value : runners_) {
        if (value != nullptr && value->ready()) return value->policyHz();
    }
    return 50.0F;
}

}  // namespace quadruped_flip_policy

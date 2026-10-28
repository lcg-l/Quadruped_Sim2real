#include "quadruped_flip_policy/flip_rknn_policy_runner.h"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <fstream>
#include <limits>
#include <sstream>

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

}  // namespace

FlipRknnPolicyRunner::FlipRknnPolicyRunner() = default;

FlipRknnPolicyRunner::~FlipRknnPolicyRunner()
{
#if defined(QUADRUPED_FLIP_POLICY_USE_RKNN) && QUADRUPED_FLIP_POLICY_USE_RKNN
    if (context_ != nullptr) rknn_destroy(reinterpret_cast<rknn_context>(context_));
#endif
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
    while (std::getline(input, line)) {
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
        reference_.push_back(frame);
    }
    if (reference_.size() != kReferenceFrameCount) {
        if (error) *error = "flip reference must contain exactly 131 frames";
        return false;
    }
    return true;
}

bool FlipRknnPolicyRunner::load(const std::string& model_path,
                                const std::string& reference_csv,
                                const JointArray& default_position,
                                const Action& action_scale, const float kp,
                                const float kd, const float torque_limit,
                                std::string* error)
{
    ready_ = false;
    model_data_.clear();
    reference_.clear();
    default_position_ = default_position;
    action_scale_ = action_scale;
    kp_ = kp;
    kd_ = kd;
    torque_limit_ = torque_limit;
    frame_ = 0U;
    last_action_.fill(0.0F);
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
    std::array<float, 6U> orientation{};
    for (std::size_t row = 0U; row < 3U; ++row) {
        for (std::size_t col = 0U; col < 2U; ++col) {
            float value = 0.0F;
            for (std::size_t axis = 0U; axis < 3U; ++axis) {
                value += observation.actual_rotation[axis * 3U + row] *
                         reference_rotation[axis * 3U + col];
            }
            orientation[row * 2U + col] = value;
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
}

}  // namespace quadruped_flip_policy

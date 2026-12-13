#include "quadruped_policy/vision_policy_runner.h"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <limits>
#include <mutex>
#include <utility>
#include <vector>

#include <yaml-cpp/yaml.h>

#if defined(QUADRUPED_POLICY_USE_RKNN) && QUADRUPED_POLICY_USE_RKNN
#include <rknn_api.h>
#endif

namespace quadruped_policy
{
namespace
{

constexpr std::size_t kDeterSize = 2U * 128U;
constexpr std::size_t kStochSize = 2U * 32U;
constexpr std::size_t kGateSize = 2U;

void setError(std::string* error, const std::string& message)
{
    if (error != nullptr) {
        *error = message;
    }
}

bool closeEnough(const double first, const double second) noexcept
{
    return std::abs(first - second) <= 1.0e-6;
}

template <typename Array>
bool finiteArray(const Array& values) noexcept
{
    return std::all_of(values.begin(), values.end(), [](const auto value) {
        return std::isfinite(static_cast<double>(value));
    });
}

bool finiteValues(const float* values, const std::size_t count) noexcept
{
    return values != nullptr &&
        std::all_of(values, values + count, [](const float value) {
            return std::isfinite(static_cast<double>(value));
        });
}

bool validateVector(const YAML::Node& node, const std::size_t size,
                    std::string& error)
{
    if (!node.IsSequence() || node.size() != size) {
        error = "vision metadata array has an unexpected length";
        return false;
    }
    return true;
}

bool validateMetadata(const std::string& path,
                      const std::string& expected_source_robot,
                      const std::array<std::string, kNumJoints>& joint_names,
                      const JointArray& default_joint_position,
                      const Action& action_scale,
                      std::string& error)
{
    YAML::Node root;
    try {
        root = YAML::LoadFile(path);
    } catch (const YAML::Exception& exception) {
        error = "failed to parse vision policy metadata: " +
            std::string(exception.what());
        return false;
    }
    if (root["format"].as<std::string>("") !=
            "proof_depth_student_policy_v1" ||
        root["model_id"].as<std::string>("") !=
            "proof_depth_student_v1" ||
        root["robot"].as<std::string>("") != expected_source_robot ||
        root["observation_dim"].as<int>(0) !=
            static_cast<int>(kVisionObservationSize) ||
        root["history_length"].as<int>(0) !=
            static_cast<int>(kVisionHistoryLength) ||
        root["action_dim"].as<int>(0) != static_cast<int>(kActionSize) ||
        root["history_order"].as<std::string>("") !=
            "frame_major_oldest_first" ||
        root["depth_frame_order"].as<std::string>("") !=
            "oldest_first_10hz") {
        error = "vision policy metadata identity or dimensions do not match";
        return false;
    }
    const auto camera = root["depth_camera"];
    const auto noise = root["depth_noise"];
    if (camera["num_output_frames"].as<int>(0) != 2 ||
        camera["height"].as<int>(0) != 27 ||
        camera["width"].as<int>(0) != 48 ||
        !closeEnough(camera["update_period"].as<double>(0.0), 0.05) ||
        !validateVector(noise["crop"], 4U, error) ||
        noise["crop"][0].as<int>(0) != 2 ||
        noise["crop"][1].as<int>(0) != 2 ||
        noise["crop"][2].as<int>(0) != 2 ||
        noise["crop"][3].as<int>(0) != 2 ||
        !validateVector(noise["depth_range"], 2U, error) ||
        !closeEnough(noise["depth_range"][0].as<double>(0.0), 0.1) ||
        !closeEnough(noise["depth_range"][1].as<double>(0.0), 2.0)) {
        error = "vision depth preprocessing contract does not match deployment";
        return false;
    }
    const auto metadata_joints = root["joint_names"];
    const auto metadata_actions = root["action_joint_names"];
    const auto metadata_defaults = root["default_joint_positions"];
    const auto metadata_scales = root["action_scales"];
    if (!validateVector(metadata_joints, kNumJoints, error) ||
        !validateVector(metadata_actions, kNumJoints, error) ||
        !validateVector(metadata_defaults, kNumJoints, error) ||
        !validateVector(metadata_scales, kNumJoints, error)) {
        return false;
    }
    for (std::size_t index = 0U; index < kNumJoints; ++index) {
        if (metadata_joints[index].as<std::string>() != joint_names[index] ||
            metadata_actions[index].as<std::string>() != joint_names[index] ||
            !closeEnough(metadata_defaults[index].as<double>(),
                         default_joint_position[index]) ||
            !closeEnough(metadata_scales[index].as<double>(),
                         action_scale[index])) {
            error = "vision policy joint contract mismatch at index " +
                std::to_string(index);
            return false;
        }
    }
    return true;
}

#if defined(QUADRUPED_POLICY_USE_RKNN) && QUADRUPED_POLICY_USE_RKNN

bool validateTensor(const rknn_tensor_attr& attribute,
                    const char* expected_name,
                    const std::vector<std::uint32_t>& expected_shape,
                    std::string& error)
{
    const std::string name(attribute.name,
                           strnlen(attribute.name, RKNN_MAX_NAME_LEN));
    if (name != expected_name) {
        error = "vision RKNN tensor name mismatch: expected " +
            std::string(expected_name) + ", got " + name;
        return false;
    }
    if (attribute.type != RKNN_TENSOR_FLOAT16 &&
        attribute.type != RKNN_TENSOR_FLOAT32) {
        error = "vision RKNN tensors must use float16 or float32";
        return false;
    }
    if (attribute.n_dims != expected_shape.size()) {
        error = "vision RKNN tensor rank mismatch: " + name;
        return false;
    }
    std::uint32_t element_count = 1U;
    for (std::size_t axis = 0U; axis < expected_shape.size(); ++axis) {
        if (attribute.dims[axis] != expected_shape[axis]) {
            error = "vision RKNN tensor shape mismatch: " + name;
            return false;
        }
        element_count *= expected_shape[axis];
    }
    if (attribute.n_elems != element_count) {
        error = "vision RKNN tensor element count mismatch: " + name;
        return false;
    }
    return true;
}

#endif

}  // namespace

void VisionObservationHistory::clear() noexcept
{
    for (auto& frame : frames_) {
        frame.fill(0.0F);
    }
    initialized_ = false;
}

void VisionObservationHistory::push(const VisionObservationFrame& frame) noexcept
{
    if (!initialized_) {
        frames_.fill(frame);
        initialized_ = true;
        return;
    }
    for (std::size_t index = 0U; index + 1U < frames_.size(); ++index) {
        frames_[index] = frames_[index + 1U];
    }
    frames_.back() = frame;
}

VisionHistoryInput VisionObservationHistory::oldestFirst() const noexcept
{
    VisionHistoryInput result{};
    std::size_t offset = 0U;
    for (const auto& frame : frames_) {
        std::copy(frame.begin(), frame.end(), result.begin() + offset);
        offset += frame.size();
    }
    return result;
}

bool buildVisionObservationFrame(const ObservationInput& input,
                                 const JointArray& default_joint_position,
                                 VisionObservationFrame& frame,
                                 std::string* error) noexcept
{
    if (!allFinite(input.base_angular_velocity) ||
        !allFinite(input.projected_gravity) || !allFinite(input.command) ||
        !allFinite(input.joint_position) || !allFinite(input.joint_velocity) ||
        !allFinite(input.last_action) || !allFinite(default_joint_position)) {
        setError(error, "vision observation contains a non-finite value");
        return false;
    }
    std::copy(input.base_angular_velocity.begin(),
              input.base_angular_velocity.end(), frame.begin());
    std::copy(input.projected_gravity.begin(), input.projected_gravity.end(),
              frame.begin() + 3U);
    std::copy(input.command.begin(), input.command.end(), frame.begin() + 6U);
    for (std::size_t joint = 0U; joint < kNumJoints; ++joint) {
        frame[9U + joint] =
            input.joint_position[joint] - default_joint_position[joint];
        frame[21U + joint] = input.joint_velocity[joint];
        frame[33U + joint] = input.last_action[joint];
    }
    if (!finiteArray(frame)) {
        setError(error, "constructed vision observation is not finite");
        return false;
    }
    if (error != nullptr) {
        error->clear();
    }
    return true;
}

class VisionPolicyRunner::Impl
{
public:
    ~Impl()
    {
#if defined(QUADRUPED_POLICY_USE_RKNN) && QUADRUPED_POLICY_USE_RKNN
        if (initialized) {
            rknn_destroy(context);
        }
#endif
    }

#if defined(QUADRUPED_POLICY_USE_RKNN) && QUADRUPED_POLICY_USE_RKNN
    rknn_context context{0};
    bool initialized{false};
    std::array<rknn_tensor_attr, 5U> input_attributes{};
#endif
    std::vector<std::uint8_t> model_data;
    std::array<float, kDeterSize> deter{};
    std::array<float, kStochSize> stoch{};
    std::array<float, kGateSize> gate{};
    bool is_ready{false};
    std::string last_error;
    std::mutex mutex;
};

VisionPolicyRunner::VisionPolicyRunner() : impl_(std::make_unique<Impl>()) {}
VisionPolicyRunner::~VisionPolicyRunner() = default;
VisionPolicyRunner::VisionPolicyRunner(VisionPolicyRunner&&) noexcept = default;
VisionPolicyRunner& VisionPolicyRunner::operator=(VisionPolicyRunner&&) noexcept = default;

bool VisionPolicyRunner::load(
    const std::string& model_path, const std::string& metadata_path,
    const std::string& expected_source_robot,
    const std::array<std::string, kNumJoints>& joint_names,
    const JointArray& default_joint_position, const Action& action_scale,
    std::string* error)
{
    std::lock_guard<std::mutex> lock(impl_->mutex);
    impl_->is_ready = false;
    impl_->last_error.clear();
#if defined(QUADRUPED_POLICY_USE_RKNN) && QUADRUPED_POLICY_USE_RKNN
    if (impl_->initialized) {
        rknn_destroy(impl_->context);
        impl_->context = 0;
        impl_->initialized = false;
    }
#endif
    impl_->model_data.clear();
    if (!std::filesystem::is_regular_file(model_path) ||
        !std::filesystem::is_regular_file(metadata_path)) {
        impl_->last_error = "vision policy model or metadata file is missing";
        setError(error, impl_->last_error);
        return false;
    }
    if (!validateMetadata(metadata_path, expected_source_robot, joint_names,
                          default_joint_position, action_scale,
                          impl_->last_error)) {
        setError(error, impl_->last_error);
        return false;
    }
#if defined(QUADRUPED_POLICY_USE_RKNN) && QUADRUPED_POLICY_USE_RKNN
    if (std::filesystem::path(model_path).extension() != ".rknn") {
        impl_->last_error = "vision policy requires an .rknn model";
        setError(error, impl_->last_error);
        return false;
    }
    std::ifstream model(model_path, std::ios::binary | std::ios::ate);
    if (!model || model.tellg() <= 0) {
        impl_->last_error = "failed to open vision RKNN model";
        setError(error, impl_->last_error);
        return false;
    }
    const auto model_size = static_cast<std::size_t>(model.tellg());
    impl_->model_data.resize(model_size);
    model.seekg(0, std::ios::beg);
    if (!model.read(reinterpret_cast<char*>(impl_->model_data.data()),
                    static_cast<std::streamsize>(model_size))) {
        impl_->last_error = "failed to read vision RKNN model";
        impl_->model_data.clear();
        setError(error, impl_->last_error);
        return false;
    }
    const int init_result = rknn_init(
        &impl_->context, impl_->model_data.data(),
        static_cast<std::uint32_t>(impl_->model_data.size()), 0, nullptr);
    if (init_result < 0) {
        impl_->last_error = "rknn_init failed for vision model with code " +
            std::to_string(init_result);
        impl_->model_data.clear();
        setError(error, impl_->last_error);
        return false;
    }
    impl_->initialized = true;
    rknn_input_output_num io{};
    if (rknn_query(impl_->context, RKNN_QUERY_IN_OUT_NUM, &io, sizeof(io)) < 0 ||
        io.n_input != 5U || io.n_output != 6U) {
        impl_->last_error = "vision RKNN must expose five inputs and six outputs";
        rknn_destroy(impl_->context);
        impl_->initialized = false;
        setError(error, impl_->last_error);
        return false;
    }
    const std::array<const char*, 5U> input_names = {
        "obs_history", "depth_image", "deter_in", "stoch_in",
        "gate_open_in"};
    const std::array<std::vector<std::uint32_t>, 5U> input_shapes = {{
        {1U, static_cast<std::uint32_t>(kVisionHistorySize)},
        {1U, static_cast<std::uint32_t>(kVisionDepthFrames),
            static_cast<std::uint32_t>(kVisionDepthHeight),
            static_cast<std::uint32_t>(kVisionDepthWidth)},
        {1U, 2U, 128U}, {1U, 2U, 32U}, {1U, 2U, 1U}}};
    const std::array<const char*, 6U> output_names = {
        "actions", "deter_out", "stoch_out", "gate_open_out",
        "raw_gate_out", "log_var_mean"};
    const std::array<std::vector<std::uint32_t>, 6U> output_shapes = {{
        {1U, 12U}, {1U, 2U, 128U}, {1U, 2U, 32U}, {1U, 2U, 1U},
        {1U, 2U, 1U}, {1U, 1U}}};
    for (std::size_t index = 0U; index < input_names.size(); ++index) {
        auto& attribute = impl_->input_attributes[index];
        attribute.index = static_cast<std::uint32_t>(index);
        if (rknn_query(impl_->context, RKNN_QUERY_INPUT_ATTR, &attribute,
                       sizeof(attribute)) < 0 ||
            !validateTensor(attribute, input_names[index], input_shapes[index],
                            impl_->last_error)) {
            rknn_destroy(impl_->context);
            impl_->initialized = false;
            setError(error, impl_->last_error);
            return false;
        }
    }
    for (std::size_t index = 0U; index < output_names.size(); ++index) {
        rknn_tensor_attr attribute{};
        attribute.index = static_cast<std::uint32_t>(index);
        if (rknn_query(impl_->context, RKNN_QUERY_OUTPUT_ATTR, &attribute,
                       sizeof(attribute)) < 0 ||
            !validateTensor(attribute, output_names[index], output_shapes[index],
                            impl_->last_error)) {
            rknn_destroy(impl_->context);
            impl_->initialized = false;
            setError(error, impl_->last_error);
            return false;
        }
    }
#else
    impl_->last_error = "vision policy requires the RKNN backend";
    setError(error, impl_->last_error);
    return false;
#endif
    impl_->deter.fill(0.0F);
    impl_->stoch.fill(0.0F);
    impl_->gate.fill(0.0F);
    impl_->is_ready = true;
    if (error != nullptr) {
        error->clear();
    }
    return true;
}

void VisionPolicyRunner::reset() noexcept
{
    std::lock_guard<std::mutex> lock(impl_->mutex);
    impl_->deter.fill(0.0F);
    impl_->stoch.fill(0.0F);
    impl_->gate.fill(0.0F);
}

bool VisionPolicyRunner::tryInfer(
    const VisionHistoryInput& observation_history,
    const VisionDepthInput& depth_image, Action& action,
    VisionPolicyTelemetry* telemetry, std::string* error)
{
    std::lock_guard<std::mutex> lock(impl_->mutex);
    if (!impl_->is_ready || !finiteArray(observation_history) ||
        !finiteArray(depth_image)) {
        impl_->last_error = !impl_->is_ready
            ? "vision policy runner is not ready"
            : "vision policy input contains a non-finite value";
        setError(error, impl_->last_error);
        return false;
    }
#if defined(QUADRUPED_POLICY_USE_RKNN) && QUADRUPED_POLICY_USE_RKNN
    std::array<rknn_input, 5U> inputs{};
    const std::array<void*, 5U> input_buffers = {
        const_cast<float*>(observation_history.data()),
        const_cast<float*>(depth_image.data()), impl_->deter.data(),
        impl_->stoch.data(), impl_->gate.data()};
    const std::array<std::size_t, 5U> input_sizes = {
        observation_history.size(), depth_image.size(), impl_->deter.size(),
        impl_->stoch.size(), impl_->gate.size()};
    for (std::size_t index = 0U; index < inputs.size(); ++index) {
        inputs[index].index = static_cast<std::uint32_t>(index);
        inputs[index].buf = input_buffers[index];
        inputs[index].size = static_cast<std::uint32_t>(
            input_sizes[index] * sizeof(float));
        inputs[index].type = RKNN_TENSOR_FLOAT32;
        inputs[index].fmt = impl_->input_attributes[index].fmt;
        inputs[index].pass_through = 0U;
    }
    int result = rknn_inputs_set(impl_->context, inputs.size(), inputs.data());
    if (result >= 0) {
        result = rknn_run(impl_->context, nullptr);
    }
    if (result < 0) {
        impl_->last_error = "vision RKNN inference failed with code " +
            std::to_string(result);
        setError(error, impl_->last_error);
        return false;
    }
    std::array<rknn_output, 6U> outputs{};
    for (std::size_t index = 0U; index < outputs.size(); ++index) {
        outputs[index].index = static_cast<std::uint32_t>(index);
        outputs[index].want_float = 1U;
    }
    result = rknn_outputs_get(impl_->context, outputs.size(), outputs.data(),
                              nullptr);
    if (result < 0) {
        impl_->last_error = "vision RKNN output retrieval failed with code " +
            std::to_string(result);
        setError(error, impl_->last_error);
        return false;
    }
    const auto output_valid = [](const rknn_output& output,
                                 const std::size_t elements) {
        return output.buf != nullptr && output.size >= elements * sizeof(float);
    };
    bool valid = output_valid(outputs[0], action.size()) &&
        output_valid(outputs[1], impl_->deter.size()) &&
        output_valid(outputs[2], impl_->stoch.size()) &&
        output_valid(outputs[3], impl_->gate.size()) &&
        output_valid(outputs[4], kGateSize) && output_valid(outputs[5], 1U);
    if (valid) {
        std::memcpy(action.data(), outputs[0].buf, action.size() * sizeof(float));
        std::memcpy(impl_->deter.data(), outputs[1].buf,
                    impl_->deter.size() * sizeof(float));
        std::memcpy(impl_->stoch.data(), outputs[2].buf,
                    impl_->stoch.size() * sizeof(float));
        std::memcpy(impl_->gate.data(), outputs[3].buf,
                    impl_->gate.size() * sizeof(float));
        const auto* raw_gate = static_cast<const float*>(outputs[4].buf);
        const auto* log_var = static_cast<const float*>(outputs[5].buf);
        valid = allFinite(action) && finiteArray(impl_->deter) &&
            finiteArray(impl_->stoch) && finiteArray(impl_->gate) &&
            finiteValues(raw_gate, kGateSize) && std::isfinite(log_var[0]);
        if (valid && telemetry != nullptr) {
            std::copy_n(raw_gate, telemetry->raw_gate.size(),
                        telemetry->raw_gate.begin());
            std::copy_n(impl_->gate.data(), telemetry->gate_open.size(),
                        telemetry->gate_open.begin());
            telemetry->log_var_mean = log_var[0];
        }
    }
    const int release_result = rknn_outputs_release(
        impl_->context, outputs.size(), outputs.data());
    if (!valid || release_result < 0) {
        impl_->last_error = !valid
            ? "vision RKNN output is invalid or non-finite"
            : "vision RKNN output release failed with code " +
                std::to_string(release_result);
        setError(error, impl_->last_error);
        return false;
    }
#else
    impl_->last_error = "vision policy requires the RKNN backend";
    setError(error, impl_->last_error);
    return false;
#endif
    impl_->last_error.clear();
    if (error != nullptr) {
        error->clear();
    }
    return true;
}

bool VisionPolicyRunner::ready() const noexcept
{
    return impl_->is_ready;
}

}  // namespace quadruped_policy

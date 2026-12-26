#include "quadruped_policy/rknn_policy_runner.h"

#include <algorithm>
#include <array>
#include <cctype>
#include <cmath>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <limits>
#include <mutex>
#include <sstream>
#include <stdexcept>
#include <utility>

#if defined(QUADRUPED_POLICY_USE_RKNN) && QUADRUPED_POLICY_USE_RKNN
#include <rknn_api.h>
#endif

#if defined(QUADRUPED_POLICY_USE_ONNXRUNTIME) && QUADRUPED_POLICY_USE_ONNXRUNTIME
#include <onnxruntime_cxx_api.h>
#endif

namespace quadruped_policy
{

namespace
{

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
    if (value.size() >= 2 &&
        ((value.front() == '"' && value.back() == '"') ||
         (value.front() == '\'' && value.back() == '\''))) {
        value = value.substr(1, value.size() - 2);
    }
    return value;
}

bool parseUnsignedList(const std::string& value,
                       std::vector<std::uint32_t>& values)
{
    const auto begin = value.find('[');
    const auto end = value.find(']', begin == std::string::npos ? 0 : begin);
    if (begin == std::string::npos || end == std::string::npos || end < begin) {
        return false;
    }
    std::string contents = value.substr(begin + 1, end - begin - 1);
    std::stringstream stream(contents);
    std::string token;
    values.clear();
    while (std::getline(stream, token, ',')) {
        token = trim(token);
        if (token.empty()) {
            continue;
        }
        try {
            const unsigned long parsed = std::stoul(token);
            if (parsed > std::numeric_limits<std::uint32_t>::max()) {
                return false;
            }
            values.push_back(static_cast<std::uint32_t>(parsed));
        } catch (const std::exception&) {
            return false;
        }
    }
    return !values.empty();
}

bool parseScalar(const std::string& value, std::size_t& result)
{
    const std::string scalar = trim(value);
    if (scalar.empty()) {
        return false;
    }
    try {
        std::size_t consumed = 0;
        const unsigned long parsed = std::stoul(scalar, &consumed);
        if (consumed != scalar.size() ||
            parsed > std::numeric_limits<std::size_t>::max()) {
            return false;
        }
        result = static_cast<std::size_t>(parsed);
        return true;
    } catch (const std::exception&) {
        return false;
    }
}

bool parseStringList(const std::string& value,
                     std::vector<std::string>& values)
{
    const auto begin = value.find('[');
    const auto end = value.find(']', begin == std::string::npos ? 0U : begin);
    if (begin == std::string::npos || end == std::string::npos || end < begin) {
        return false;
    }
    std::stringstream stream(value.substr(begin + 1U, end - begin - 1U));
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

bool parseFloatList(const std::string& value, std::vector<float>& values)
{
    std::vector<std::string> tokens;
    if (!parseStringList(value, tokens)) {
        return false;
    }
    values.clear();
    values.reserve(tokens.size());
    for (const std::string& token : tokens) {
        try {
            std::size_t consumed = 0U;
            const float parsed = std::stof(token, &consumed);
            if (consumed != token.size() || !std::isfinite(parsed)) {
                return false;
            }
            values.push_back(parsed);
        } catch (const std::exception&) {
            return false;
        }
    }
    return true;
}

bool parseFloatingTensorType(const std::string& value, TensorType& type)
{
    std::string name = stripQuotes(value);
    std::transform(name.begin(), name.end(), name.begin(),
                   [](const unsigned char character) {
                       return static_cast<char>(std::tolower(character));
                   });
    if (name == "float32") {
        type = TensorType::Float32;
        return true;
    }
    if (name == "float16") {
        type = TensorType::Float16;
        return true;
    }
    type = TensorType::Unknown;
    return false;
}


#if defined(QUADRUPED_POLICY_USE_RKNN) && QUADRUPED_POLICY_USE_RKNN

TensorType tensorType(rknn_tensor_type type)
{
    switch (type) {
        case RKNN_TENSOR_FLOAT32: return TensorType::Float32;
        case RKNN_TENSOR_FLOAT16: return TensorType::Float16;
        case RKNN_TENSOR_INT8: return TensorType::Int8;
        case RKNN_TENSOR_UINT8: return TensorType::UInt8;
        case RKNN_TENSOR_INT16: return TensorType::Int16;
        case RKNN_TENSOR_UINT16: return TensorType::UInt16;
        case RKNN_TENSOR_INT32: return TensorType::Int32;
        case RKNN_TENSOR_UINT32: return TensorType::UInt32;
        case RKNN_TENSOR_INT64: return TensorType::Int64;
        case RKNN_TENSOR_BOOL: return TensorType::Boolean;
        default: return TensorType::Unknown;
    }
}

TensorInfo tensorInfo(const rknn_tensor_attr& attribute)
{
    TensorInfo info;
    const std::size_t name_length =
        strnlen(attribute.name, RKNN_MAX_NAME_LEN);
    info.name.assign(attribute.name, name_length);
    info.type = tensorType(attribute.type);
    info.dimensions.reserve(attribute.n_dims);
    for (std::uint32_t i = 0; i < attribute.n_dims; ++i) {
        info.dimensions.push_back(attribute.dims[i]);
    }
    info.element_count = attribute.n_elems;
    info.byte_size = attribute.size;
    return info;
}

class RknnBackend final : public IPolicyBackend
{
public:
    ~RknnBackend() override
    {
        std::lock_guard<std::mutex> lock(mutex_);
        unloadUnlocked();
    }

    bool load(const std::string& model_path,
              ModelTensorContract& contract,
              std::string& error) override
    {
        std::lock_guard<std::mutex> lock(mutex_);
        unloadUnlocked();

        std::ifstream file(model_path, std::ios::binary | std::ios::ate);
        if (!file) {
            error = "RKNN model file could not be opened: " + model_path;
            return false;
        }
        const std::streampos end = file.tellg();
        if (end <= 0) {
            error = "RKNN model file is empty: " + model_path;
            return false;
        }
        const std::size_t model_size = static_cast<std::size_t>(end);
        if (model_size > std::numeric_limits<std::uint32_t>::max()) {
            error = "RKNN model file is larger than the RKNN API size limit";
            return false;
        }
        model_data_.resize(model_size);
        file.seekg(0, std::ios::beg);
        if (!file.read(reinterpret_cast<char*>(model_data_.data()),
                       static_cast<std::streamsize>(end))) {
            error = "RKNN model file read failed: " + model_path;
            model_data_.clear();
            return false;
        }

        const int init_result = rknn_init(
            &context_, model_data_.data(), static_cast<std::uint32_t>(model_data_.size()),
            0, nullptr);
        if (init_result < 0) {
            error = "rknn_init failed with code " +
                    std::to_string(init_result);
            model_data_.clear();
            return false;
        }
        initialized_ = true;

        rknn_input_output_num io{};
        const int io_result = rknn_query(
            context_, RKNN_QUERY_IN_OUT_NUM, &io, sizeof(io));
        if (io_result < 0) {
            error = "rknn_query IO counts failed with code " +
                    std::to_string(io_result);
            unloadUnlocked();
            return false;
        }
        contract.input_count = io.n_input;
        contract.output_count = io.n_output;

        if (io.n_input > 0) {
            rknn_tensor_attr attribute{};
            attribute.index = 0;
            const int result = rknn_query(
                context_, RKNN_QUERY_INPUT_ATTR, &attribute, sizeof(attribute));
            if (result < 0) {
                error = "rknn_query input attributes failed with code " +
                        std::to_string(result);
                unloadUnlocked();
                return false;
            }
            if (attribute.n_dims > RKNN_MAX_DIMS) {
                error = "RKNN input tensor reports too many dimensions";
                unloadUnlocked();
                return false;
            }
            contract.input = tensorInfo(attribute);
        }
        if (io.n_output > 0) {
            rknn_tensor_attr attribute{};
            attribute.index = 0;
            const int result = rknn_query(
                context_, RKNN_QUERY_OUTPUT_ATTR, &attribute, sizeof(attribute));
            if (result < 0) {
                error = "rknn_query output attributes failed with code " +
                        std::to_string(result);
                unloadUnlocked();
                return false;
            }
            if (attribute.n_dims > RKNN_MAX_DIMS) {
                error = "RKNN output tensor reports too many dimensions";
                unloadUnlocked();
                return false;
            }
            contract.output = tensorInfo(attribute);
        }
        return true;
    }

    bool infer(const PolicyInput& input,
               Action& action,
               std::string& error) override
    {
        std::lock_guard<std::mutex> lock(mutex_);
        if (!initialized_) {
            error = "RKNN backend is not loaded";
            return false;
        }

        rknn_input rknn_input_data{};
        rknn_input_data.index = 0;
        rknn_input_data.buf = const_cast<float*>(input.data());
        rknn_input_data.size = static_cast<std::uint32_t>(sizeof(float) * input.size());
        rknn_input_data.type = RKNN_TENSOR_FLOAT32;
        rknn_input_data.fmt = RKNN_TENSOR_NHWC;
        rknn_input_data.pass_through = 0U;

        int result = rknn_inputs_set(context_, 1, &rknn_input_data);
        if (result < 0) {
            error = "rknn_inputs_set failed with code " + std::to_string(result);
            return false;
        }
        result = rknn_run(context_, nullptr);
        if (result < 0) {
            error = "rknn_run failed with code " + std::to_string(result);
            return false;
        }

        rknn_output output{};
        output.index = 0;
        output.want_float = 1U;
        result = rknn_outputs_get(context_, 1, &output, nullptr);
        if (result < 0) {
            error = "rknn_outputs_get failed with code " +
                    std::to_string(result);
            return false;
        }

        bool valid = output.buf != nullptr &&
                     output.size >= sizeof(float) * action.size();
        if (valid) {
            std::memcpy(action.data(), output.buf, sizeof(float) * action.size());
        } else {
            error = "RKNN output buffer is null or smaller than 12 float values";
        }

        const int release_result = rknn_outputs_release(context_, 1, &output);
        if (release_result < 0 && valid) {
            error = "rknn_outputs_release failed with code " +
                    std::to_string(release_result);
            valid = false;
        }
        return valid;
    }

    void unload() noexcept override
    {
        std::lock_guard<std::mutex> lock(mutex_);
        unloadUnlocked();
    }

    const char* name() const noexcept override { return "npu"; }

private:
    void unloadUnlocked() noexcept
    {
        if (initialized_) {
            rknn_destroy(context_);
            context_ = 0;
            initialized_ = false;
        }
        model_data_.clear();
    }

    rknn_context context_{0};
    bool initialized_{false};
    std::vector<std::uint8_t> model_data_;
    std::mutex mutex_;
};

#endif

class DisabledBackend final : public IPolicyBackend
{
public:
    explicit DisabledBackend(std::string backend) : backend_(std::move(backend)) {}

    bool load(const std::string&, ModelTensorContract&, std::string& error) override
    {
        error = backend_ == "npu"
                    ? "RKNN backend is unavailable in this build; enable "
                      "QUADRUPED_POLICY_USE_RKNN"
                    : "CPU ONNX backend is unavailable in this build; install "
                      "ONNX Runtime and enable QUADRUPED_POLICY_USE_ONNXRUNTIME";
        return false;
    }

    bool infer(const PolicyInput&, Action&, std::string& error) override
    {
        error = backend_ + " policy backend is unavailable";
        return false;
    }

    void unload() noexcept override {}

    const char* name() const noexcept override { return backend_.c_str(); }

private:
    std::string backend_;
};

#if defined(QUADRUPED_POLICY_USE_ONNXRUNTIME) && QUADRUPED_POLICY_USE_ONNXRUNTIME

TensorType onnxTensorType(const ONNXTensorElementDataType type)
{
    return type == ONNX_TENSOR_ELEMENT_DATA_TYPE_FLOAT
               ? TensorType::Float32
               : TensorType::Unknown;
}

bool readOnnxTensorInfo(const Ort::Session& session,
                        const std::size_t index,
                        const bool input,
                        TensorInfo& info,
                        std::string& error)
{
    Ort::AllocatorWithDefaultOptions allocator;
    const auto name = input ? session.GetInputNameAllocated(index, allocator)
                            : session.GetOutputNameAllocated(index, allocator);
    if (!name) {
        error = "ONNX Runtime returned an empty tensor name";
        return false;
    }
    info.name = name.get();

    const auto type_info = input ? session.GetInputTypeInfo(index)
                                 : session.GetOutputTypeInfo(index);
    const auto tensor_info = type_info.GetTensorTypeAndShapeInfo();
    info.type = onnxTensorType(tensor_info.GetElementType());
    if (info.type == TensorType::Unknown) {
        error = "ONNX policy tensors must use float32";
        return false;
    }
    const auto shape = tensor_info.GetShape();
    info.dimensions.reserve(shape.size());
    std::uint64_t element_count = 1U;
    for (std::size_t axis = 0U; axis < shape.size(); ++axis) {
        const auto dimension = shape[axis];
        const std::int64_t resolved_dimension =
            dimension == -1 && axis == 0U ? 1 : dimension;
        if (resolved_dimension <= 0 ||
            static_cast<std::uint64_t>(resolved_dimension) >
                std::numeric_limits<std::uint32_t>::max()) {
            error = "ONNX policy tensors must have fixed positive dimensions";
            return false;
        }
        info.dimensions.push_back(static_cast<std::uint32_t>(resolved_dimension));
        element_count *= static_cast<std::uint64_t>(resolved_dimension);
    }
    if (element_count > std::numeric_limits<std::uint32_t>::max()) {
        error = "ONNX policy tensor is too large";
        return false;
    }
    info.element_count = static_cast<std::uint32_t>(element_count);
    info.byte_size = info.element_count * sizeof(float);
    return true;
}

class CpuOnnxBackend final : public IPolicyBackend
{
public:
    CpuOnnxBackend()
        : env_(ORT_LOGGING_LEVEL_WARNING, "quadruped_policy")
    {
        session_options_.SetExecutionMode(ORT_SEQUENTIAL);
        session_options_.SetIntraOpNumThreads(1);
        session_options_.SetInterOpNumThreads(1);
        session_options_.SetGraphOptimizationLevel(GraphOptimizationLevel::ORT_ENABLE_ALL);
    }

    bool load(const std::string& model_path,
              ModelTensorContract& contract,
              std::string& error) override
    {
        std::lock_guard<std::mutex> lock(mutex_);
        unloadUnlocked();
        if (model_path.empty()) {
            error = "CPU ONNX model path is empty";
            return false;
        }
        if (std::filesystem::path(model_path).extension() != ".onnx") {
            error = "CPU backend requires an .onnx model: " + model_path;
            return false;
        }
        try {
            session_ = std::make_unique<Ort::Session>(env_, model_path.c_str(),
                                                       session_options_);
            const std::size_t input_count = session_->GetInputCount();
            const std::size_t output_count = session_->GetOutputCount();
            contract.input_count = static_cast<std::uint32_t>(input_count);
            contract.output_count = static_cast<std::uint32_t>(output_count);
            if (input_count != 1U || output_count != 1U) {
                error = "CPU ONNX policy must expose exactly one input and one output";
                unloadUnlocked();
                return false;
            }
            if (!readOnnxTensorInfo(*session_, 0U, true, contract.input, error) ||
                !readOnnxTensorInfo(*session_, 0U, false, contract.output, error)) {
                unloadUnlocked();
                return false;
            }
            input_name_ = contract.input.name;
            output_name_ = contract.output.name;
            return true;
        } catch (const Ort::Exception& exception) {
            error = "ONNX Runtime failed to load model: " +
                    std::string(exception.what());
            unloadUnlocked();
            return false;
        }
    }

    bool infer(const PolicyInput& input,
               Action& action,
               std::string& error) override
    {
        std::lock_guard<std::mutex> lock(mutex_);
        if (!session_) {
            error = "CPU ONNX backend is not loaded";
            return false;
        }
        try {
            const std::array<std::int64_t, 2U> shape = {
                1, static_cast<std::int64_t>(input.size())};
            Ort::MemoryInfo memory_info = Ort::MemoryInfo::CreateCpu(
                OrtArenaAllocator, OrtMemTypeDefault);
            Ort::Value input_tensor = Ort::Value::CreateTensor<float>(
                memory_info, const_cast<float*>(input.data()), input.size(),
                shape.data(), shape.size());
            const char* input_name = input_name_.c_str();
            const char* output_name = output_name_.c_str();
            const OrtApi* api = OrtGetApiBase()->GetApi(ORT_API_VERSION);
            if (api == nullptr) {
                error = "CPU ONNX Runtime C API is unavailable";
                return false;
            }
            const OrtValue* raw_input = input_tensor;
            OrtValue* raw_output = nullptr;
            OrtStatus* status = api->Run(
                *session_, nullptr, &input_name, &raw_input, 1U,
                &output_name, 1U, &raw_output);
            const auto capture_status = [api, &error](
                                            OrtStatus* runtime_status,
                                            const char* prefix) {
                if (runtime_status == nullptr) return true;
                const char* message = api->GetErrorMessage(runtime_status);
                error = std::string(prefix) +
                    (message != nullptr ? message : "ONNX Runtime error");
                api->ReleaseStatus(runtime_status);
                return false;
            };
            if (!capture_status(status, "CPU ONNX inference failed: ")) {
                if (raw_output != nullptr) api->ReleaseValue(raw_output);
                return false;
            }
            if (raw_output == nullptr) {
                error = "CPU ONNX inference returned a null output";
                return false;
            }
            struct OutputGuard
            {
                const OrtApi* api;
                OrtValue* output;
                ~OutputGuard() { api->ReleaseValue(output); }
            } output_guard{api, raw_output};

            OrtTensorTypeAndShapeInfo* tensor_info = nullptr;
            status = api->GetTensorTypeAndShape(raw_output, &tensor_info);
            if (!capture_status(status, "CPU ONNX output metadata failed: ")) {
                return false;
            }
            struct TensorInfoGuard
            {
                const OrtApi* api;
                OrtTensorTypeAndShapeInfo* info;
                ~TensorInfoGuard() { api->ReleaseTensorTypeAndShapeInfo(info); }
            } tensor_info_guard{api, tensor_info};

            ONNXTensorElementDataType element_type =
                ONNX_TENSOR_ELEMENT_DATA_TYPE_UNDEFINED;
            std::size_t element_count = 0U;
            if (!capture_status(
                    api->GetTensorElementType(tensor_info, &element_type),
                    "CPU ONNX output type failed: ") ||
                !capture_status(
                    api->GetTensorShapeElementCount(tensor_info, &element_count),
                    "CPU ONNX output shape failed: ")) {
                return false;
            }
            if (element_type != ONNX_TENSOR_ELEMENT_DATA_TYPE_FLOAT ||
                element_count != kActionSize) {
                error = "CPU ONNX output must be float32 with 12 values";
                return false;
            }
            void* raw_data = nullptr;
            if (!capture_status(
                    api->GetTensorMutableData(raw_output, &raw_data),
                    "CPU ONNX output data failed: ")) {
                return false;
            }
            const float* output = static_cast<const float*>(raw_data);
            std::copy(output, output + action.size(), action.begin());
            if (!allFinite(action)) {
                error = "CPU ONNX output contains non-finite values";
                return false;
            }
            return true;
        } catch (const std::exception& exception) {
            error = "CPU ONNX inference failed: " + std::string(exception.what());
            return false;
        }
    }

    void unload() noexcept override
    {
        std::lock_guard<std::mutex> lock(mutex_);
        unloadUnlocked();
    }

    const char* name() const noexcept override { return "cpu"; }

private:
    void unloadUnlocked() noexcept
    {
        session_.reset();
        input_name_.clear();
        output_name_.clear();
    }

    Ort::Env env_;
    Ort::SessionOptions session_options_;
    std::unique_ptr<Ort::Session> session_;
    std::string input_name_;
    std::string output_name_;
    std::mutex mutex_;
};

#endif

}  // 命名空间结束。

std::unique_ptr<IPolicyBackend> makeDefaultPolicyBackend()
{
#if defined(QUADRUPED_POLICY_USE_RKNN) && QUADRUPED_POLICY_USE_RKNN
    return std::make_unique<RknnBackend>();
#elif defined(QUADRUPED_POLICY_USE_ONNXRUNTIME) && QUADRUPED_POLICY_USE_ONNXRUNTIME
    return std::make_unique<CpuOnnxBackend>();
#else
    return std::make_unique<DisabledBackend>("auto");
#endif
}

std::unique_ptr<IPolicyBackend> makePolicyBackend(const std::string& backend)
{
    if (backend == "npu") {
#if defined(QUADRUPED_POLICY_USE_RKNN) && QUADRUPED_POLICY_USE_RKNN
        return std::make_unique<RknnBackend>();
#else
        return std::make_unique<DisabledBackend>("npu");
#endif
    }
    if (backend == "cpu") {
#if defined(QUADRUPED_POLICY_USE_ONNXRUNTIME) && QUADRUPED_POLICY_USE_ONNXRUNTIME
        return std::make_unique<CpuOnnxBackend>();
#else
        return std::make_unique<DisabledBackend>("cpu");
#endif
    }
    return std::make_unique<DisabledBackend>(backend);
}

RknnPolicyRunner::RknnPolicyRunner(std::unique_ptr<IPolicyBackend> backend)
    : backend_(backend ? std::move(backend) : makeDefaultPolicyBackend())
{
}

RknnPolicyRunner::~RknnPolicyRunner()
{
    if (backend_) {
        backend_->unload();
    }
}

RknnPolicyRunner::RknnPolicyRunner(RknnPolicyRunner&& other) noexcept = default;

RknnPolicyRunner& RknnPolicyRunner::operator=(RknnPolicyRunner&& other) noexcept =
    default;

const char* RknnPolicyRunner::backendName() const noexcept
{
    return backend_ ? backend_->name() : "none";
}

namespace
{

bool validateTensors(const ModelTensorContract& contract, std::string* error)
{
    if (contract.input_count != 1 || contract.output_count != 1) {
        setError(error, "policy must expose exactly one input and one output tensor");
        return false;
    }
    const auto is_supported_floating_type = [](const TensorType type) {
        return type == TensorType::Float16 || type == TensorType::Float32;
    };
    if (!is_supported_floating_type(contract.input.type) ||
        !is_supported_floating_type(contract.output.type)) {
        setError(error,
                 "policy input and output tensor attributes must be "
                 "float16 or float32");
        return false;
    }
    if (contract.input.name != kExpectedInputName ||
        contract.output.name != kExpectedOutputName) {
        setError(error,
                 "policy tensor names must be obs_history and actions");
        return false;
    }
    return true;
}

}  // namespace

bool RknnPolicyRunner::validateContract(const ModelTensorContract& contract,
                                        std::string* error)
{
    if (!validateTensors(contract, error)) {
        return false;
    }
    const std::vector<std::uint32_t> expected_input = {
        1U, static_cast<std::uint32_t>(kSingleObservationSize * 5U)};
    const std::vector<std::uint32_t> expected_output = {
        1U, static_cast<std::uint32_t>(kActionSize)};
    if (contract.input.dimensions != expected_input) {
        setError(error, "policy input shape must be [1,235]");
        return false;
    }
    if (contract.input.element_count != 0 &&
        contract.input.element_count != kSingleObservationSize * 5U) {
        setError(error, "policy input element count must be 235");
        return false;
    }
    if (contract.output.dimensions != expected_output) {
        setError(error, "policy output shape must be [1,12]");
        return false;
    }
    if (contract.output.element_count != 0 &&
        contract.output.element_count != kActionSize) {
        setError(error, "policy output element count must be 12");
        return false;
    }
    return true;
}

bool RknnPolicyRunner::validateContract(const ModelTensorContract& contract,
                                        const PolicyProfile& profile,
                                        std::string* error)
{
    std::string profile_error;
    if (!profile.validate(&profile_error)) {
        setError(error, "invalid policy profile: " + profile_error);
        return false;
    }
    if (!validateTensors(contract, error)) {
        return false;
    }
    if (contract.input.name != profile.input_name) {
        setError(error, "policy input tensor name does not match profile");
        return false;
    }
    if (contract.output.name != profile.output_name) {
        setError(error, "policy output tensor name does not match profile");
        return false;
    }
    if (contract.input.dimensions != profile.input_shape ||
        contract.output.dimensions != profile.output_shape) {
        setError(error, "policy tensor shape does not match profile");
        return false;
    }
    if ((contract.input.element_count != 0U &&
         contract.input.element_count != profile.input_shape[1]) ||
        (contract.output.element_count != 0U &&
         contract.output.element_count != profile.output_shape[1])) {
        setError(error, "policy tensor element count does not match profile");
        return false;
    }
    setError(error, std::string());
    return true;
}

bool RknnPolicyRunner::load(const std::string& model_path,
                            const PolicyProfile& profile,
                            std::string* error)
{
    ready_ = false;
    contract_ = ModelTensorContract{};
    last_error_.clear();
    if (backend_) {
        backend_->unload();
    }

    if (model_path.empty()) {
        last_error_ = "policy model path is empty";
        setError(error, last_error_);
        return false;
    }
    if (!backend_) {
        last_error_ = "policy backend is null";
        setError(error, last_error_);
        return false;
    }

    std::string backend_error;
    if (!backend_->load(model_path, contract_, backend_error)) {
        last_error_ = backend_error.empty() ? "policy backend load failed"
                                             : backend_error;
        backend_->unload();
        setError(error, last_error_);
        return false;
    }

    std::string contract_error;
    const bool valid_contract =
        validateContract(contract_, profile, &contract_error);
    if (!valid_contract) {
        last_error_ = contract_error;
        backend_->unload();
        setError(error, last_error_);
        return false;
    }

    ready_ = true;
    setError(error, std::string());
    return true;
}

bool RknnPolicyRunner::tryInfer(const PolicyInput& input,
                                Action& action,
                                std::string* error)
{
    if (!ready_) {
        const std::string message = last_error_.empty()
                                        ? "policy runner is not ready"
                                        : last_error_;
        setError(error, message);
        return false;
    }
    if (!allFinite(input)) {
        setError(error, "policy input contains a non-finite value");
        return false;
    }
    if (contract_.input.element_count != input.size()) {
        setError(error, "policy input length does not match loaded model contract");
        return false;
    }
    if (!backend_) {
        setError(error, "policy backend is null");
        return false;
    }

    Action candidate{};
    std::string backend_error;
    if (!backend_->infer(input, candidate, backend_error)) {
        last_error_ = backend_error.empty() ? "policy inference failed"
                                             : backend_error;
        setError(error, last_error_);
        return false;
    }
    if (!allFinite(candidate)) {
        last_error_ = "policy output contains a non-finite value";
        setError(error, last_error_);
        return false;
    }

    action = candidate;
    last_error_.clear();
    setError(error, std::string());
    return true;
}

Action RknnPolicyRunner::infer(const PolicyInput& input)
{
    Action action{};
    std::string error;
    if (!tryInfer(input, action, &error)) {
        throw std::runtime_error(error.empty() ? "policy inference failed" : error);
    }
    return action;
}

}  // 命名空间结束：quadruped_policy

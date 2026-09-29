#include "quadruped_policy/rknn_policy_runner.h"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstring>
#include <fstream>
#include <limits>
#include <mutex>
#include <sstream>
#include <stdexcept>
#include <utility>

#if defined(QUADRUPED_POLICY_USE_RKNN) && QUADRUPED_POLICY_USE_RKNN
#include <rknn_api.h>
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

constexpr std::array<const char*, kNumJoints> kExpectedJointOrder = {
    "FL_hip_joint", "FL_thigh_joint", "FL_calf_joint",
    "FR_hip_joint", "FR_thigh_joint", "FR_calf_joint",
    "RL_hip_joint", "RL_thigh_joint", "RL_calf_joint",
    "RR_hip_joint", "RR_thigh_joint", "RR_calf_joint",
};

constexpr std::array<std::uint32_t, 64> kSha256Constants = {
    0x428a2f98U, 0x71374491U, 0xb5c0fbcfU, 0xe9b5dba5U,
    0x3956c25bU, 0x59f111f1U, 0x923f82a4U, 0xab1c5ed5U,
    0xd807aa98U, 0x12835b01U, 0x243185beU, 0x550c7dc3U,
    0x72be5d74U, 0x80deb1feU, 0x9bdc06a7U, 0xc19bf174U,
    0xe49b69c1U, 0xefbe4786U, 0x0fc19dc6U, 0x240ca1ccU,
    0x2de92c6fU, 0x4a7484aaU, 0x5cb0a9dcU, 0x76f988daU,
    0x983e5152U, 0xa831c66dU, 0xb00327c8U, 0xbf597fc7U,
    0xc6e00bf3U, 0xd5a79147U, 0x06ca6351U, 0x14292967U,
    0x27b70a85U, 0x2e1b2138U, 0x4d2c6dfcU, 0x53380d13U,
    0x650a7354U, 0x766a0abbU, 0x81c2c92eU, 0x92722c85U,
    0xa2bfe8a1U, 0xa81a664bU, 0xc24b8b70U, 0xc76c51a3U,
    0xd192e819U, 0xd6990624U, 0xf40e3585U, 0x106aa070U,
    0x19a4c116U, 0x1e376c08U, 0x2748774cU, 0x34b0bcb5U,
    0x391c0cb3U, 0x4ed8aa4aU, 0x5b9cca4fU, 0x682e6ff3U,
    0x748f82eeU, 0x78a5636fU, 0x84c87814U, 0x8cc70208U,
    0x90befffaU, 0xa4506cebU, 0xbef9a3f7U, 0xc67178f2U,
};

std::uint32_t rotateRight(const std::uint32_t value,
                          const unsigned int shift) noexcept
{
    return (value >> shift) | (value << (32U - shift));
}

class Sha256
{
public:
    void update(const std::uint8_t* data, const std::size_t size) noexcept
    {
        total_bytes_ += static_cast<std::uint64_t>(size);
        std::size_t offset = 0U;
        while (offset < size) {
            const std::size_t count =
                std::min(buffer_.size() - buffer_size_, size - offset);
            std::copy_n(data + offset, count, buffer_.data() + buffer_size_);
            buffer_size_ += count;
            offset += count;
            if (buffer_size_ == buffer_.size()) {
                transform(buffer_.data());
                buffer_size_ = 0U;
            }
        }
    }

    std::string finish() noexcept
    {
        const std::uint64_t total_bits = total_bytes_ * 8U;
        buffer_[buffer_size_++] = 0x80U;
        if (buffer_size_ > 56U) {
            std::fill(buffer_.begin() + buffer_size_, buffer_.end(), 0U);
            transform(buffer_.data());
            buffer_size_ = 0U;
        }
        std::fill(buffer_.begin() + buffer_size_, buffer_.begin() + 56U, 0U);
        for (std::size_t index = 0U; index < 8U; ++index) {
            buffer_[63U - index] = static_cast<std::uint8_t>(
                total_bits >> static_cast<unsigned int>(index * 8U));
        }
        transform(buffer_.data());

        constexpr char kHex[] = "0123456789abcdef";
        std::string result(64U, '0');
        std::size_t output = 0U;
        for (const std::uint32_t word : state_) {
            for (int shift = 28; shift >= 0; shift -= 4) {
                result[output++] = kHex[(word >> shift) & 0x0fU];
            }
        }
        return result;
    }

private:
    void transform(const std::uint8_t* block) noexcept
    {
        std::array<std::uint32_t, 64> words{};
        for (std::size_t index = 0U; index < 16U; ++index) {
            const std::size_t offset = index * 4U;
            words[index] =
                (static_cast<std::uint32_t>(block[offset]) << 24U) |
                (static_cast<std::uint32_t>(block[offset + 1U]) << 16U) |
                (static_cast<std::uint32_t>(block[offset + 2U]) << 8U) |
                static_cast<std::uint32_t>(block[offset + 3U]);
        }
        for (std::size_t index = 16U; index < words.size(); ++index) {
            const std::uint32_t sigma0 =
                rotateRight(words[index - 15U], 7U) ^
                rotateRight(words[index - 15U], 18U) ^
                (words[index - 15U] >> 3U);
            const std::uint32_t sigma1 =
                rotateRight(words[index - 2U], 17U) ^
                rotateRight(words[index - 2U], 19U) ^
                (words[index - 2U] >> 10U);
            words[index] = words[index - 16U] + sigma0 +
                           words[index - 7U] + sigma1;
        }

        std::uint32_t a = state_[0];
        std::uint32_t b = state_[1];
        std::uint32_t c = state_[2];
        std::uint32_t d = state_[3];
        std::uint32_t e = state_[4];
        std::uint32_t f = state_[5];
        std::uint32_t g = state_[6];
        std::uint32_t h = state_[7];
        for (std::size_t index = 0U; index < words.size(); ++index) {
            const std::uint32_t sum1 = rotateRight(e, 6U) ^
                                       rotateRight(e, 11U) ^
                                       rotateRight(e, 25U);
            const std::uint32_t choose = (e & f) ^ ((~e) & g);
            const std::uint32_t temp1 = h + sum1 + choose +
                                        kSha256Constants[index] + words[index];
            const std::uint32_t sum0 = rotateRight(a, 2U) ^
                                       rotateRight(a, 13U) ^
                                       rotateRight(a, 22U);
            const std::uint32_t majority = (a & b) ^ (a & c) ^ (b & c);
            const std::uint32_t temp2 = sum0 + majority;
            h = g;
            g = f;
            f = e;
            e = d + temp1;
            d = c;
            c = b;
            b = a;
            a = temp1 + temp2;
        }
        state_[0] += a;
        state_[1] += b;
        state_[2] += c;
        state_[3] += d;
        state_[4] += e;
        state_[5] += f;
        state_[6] += g;
        state_[7] += h;
    }

    std::array<std::uint32_t, 8> state_{{
        0x6a09e667U, 0xbb67ae85U, 0x3c6ef372U, 0xa54ff53aU,
        0x510e527fU, 0x9b05688cU, 0x1f83d9abU, 0x5be0cd19U,
    }};
    std::array<std::uint8_t, 64> buffer_{};
    std::size_t buffer_size_{0U};
    std::uint64_t total_bytes_{0U};
};

bool fileSha256(const std::string& path,
                std::string& digest,
                std::string& error)
{
    std::ifstream stream(path, std::ios::binary);
    if (!stream) {
        error = "model hash could not open file: " + path;
        return false;
    }
    Sha256 hash;
    std::array<char, 65536> buffer{};
    while (stream) {
        stream.read(buffer.data(), static_cast<std::streamsize>(buffer.size()));
        const std::streamsize count = stream.gcount();
        if (count > 0) {
            hash.update(reinterpret_cast<const std::uint8_t*>(buffer.data()),
                        static_cast<std::size_t>(count));
        }
    }
    if (!stream.eof()) {
        error = "model hash read failed: " + path;
        return false;
    }
    digest = hash.finish();
    return true;
}

struct MetadataRequirements
{
    bool saw_known_field{false};
    bool has_input_name{false};
    bool has_output_name{false};
    bool has_input_shape{false};
    bool has_output_shape{false};
    bool has_single_observation_size{false};
    bool has_history_length{false};
    bool has_action_size{false};
    bool has_history_order{false};
    bool has_joint_order{false};
    bool has_action_scale{false};
    bool has_model_sha256{false};
    bool has_source_onnx_input_dtype{false};
    bool has_source_onnx_output_dtype{false};
    bool has_rknn_input_dtype{false};
    bool has_rknn_output_dtype{false};
    std::string input_name;
    std::string output_name;
    std::vector<std::uint32_t> input_shape;
    std::vector<std::uint32_t> output_shape;
    std::size_t single_observation_size{0};
    std::size_t history_length{0};
    std::size_t action_size{0};
    std::string history_order;
    std::vector<std::string> joint_order;
    std::vector<float> action_scale;
    std::string model_sha256;
    TensorType source_onnx_input_dtype{TensorType::Unknown};
    TensorType source_onnx_output_dtype{TensorType::Unknown};
    TensorType rknn_input_dtype{TensorType::Unknown};
    TensorType rknn_output_dtype{TensorType::Unknown};
};

bool parseMetadata(const std::string& path,
                   MetadataRequirements& metadata,
                   std::string& error)
{
    std::ifstream stream(path);
    if (!stream) {
        error = "metadata file could not be opened: " + path;
        return false;
    }

    std::string active_sequence;
    std::string line;
    std::size_t line_number = 0;
    while (std::getline(stream, line)) {
        ++line_number;
        const auto comment = line.find('#');
        if (comment != std::string::npos) {
            line.erase(comment);
        }
        const std::size_t indentation = line.find_first_not_of(' ');
        line = trim(std::move(line));
        if (line.empty()) {
            continue;
        }
        if (indentation != 0U && !active_sequence.empty() &&
            line.size() >= 2U && line[0] == '-' &&
            std::isspace(static_cast<unsigned char>(line[1]))) {
            const std::string item = stripQuotes(line.substr(2U));
            if (active_sequence == "joint_order") {
                metadata.joint_order.push_back(item);
            } else if (active_sequence == "action_scale") {
                std::vector<float> parsed;
                if (!parseFloatList("[" + item + "]", parsed) ||
                    parsed.size() != 1U) {
                    error = "invalid action_scale in metadata line " +
                            std::to_string(line_number);
                    return false;
                }
                metadata.action_scale.push_back(parsed.front());
            }
            continue;
        }
        if (indentation != 0U) {
            continue;
        }
        active_sequence.clear();
        const auto colon = line.find(':');
        if (colon == std::string::npos) {
            continue;
        }
        const std::string key = trim(line.substr(0, colon));
        const std::string value = trim(line.substr(colon + 1));

        if (key == "input_name") {
            metadata.saw_known_field = metadata.has_input_name = true;
            metadata.input_name = stripQuotes(value);
        } else if (key == "output_name") {
            metadata.saw_known_field = metadata.has_output_name = true;
            metadata.output_name = stripQuotes(value);
        } else if (key == "input_shape") {
            metadata.saw_known_field = metadata.has_input_shape =
                parseUnsignedList(value, metadata.input_shape);
            if (!metadata.has_input_shape) {
                error = "invalid input_shape in metadata line " +
                        std::to_string(line_number);
                return false;
            }
        } else if (key == "output_shape") {
            metadata.saw_known_field = metadata.has_output_shape =
                parseUnsignedList(value, metadata.output_shape);
            if (!metadata.has_output_shape) {
                error = "invalid output_shape in metadata line " +
                        std::to_string(line_number);
                return false;
            }
        } else if (key == "single_observation_size") {
            metadata.saw_known_field = metadata.has_single_observation_size =
                parseScalar(value, metadata.single_observation_size);
            if (!metadata.has_single_observation_size) {
                error = "invalid single_observation_size in metadata line " +
                        std::to_string(line_number);
                return false;
            }
        } else if (key == "history_length") {
            metadata.saw_known_field = metadata.has_history_length =
                parseScalar(value, metadata.history_length);
            if (!metadata.has_history_length) {
                error = "invalid history_length in metadata line " +
                        std::to_string(line_number);
                return false;
            }
        } else if (key == "action_size") {
            metadata.saw_known_field = metadata.has_action_size =
                parseScalar(value, metadata.action_size);
            if (!metadata.has_action_size) {
                error = "invalid action_size in metadata line " +
                        std::to_string(line_number);
                return false;
            }
        } else if (key == "history_order") {
            metadata.saw_known_field = metadata.has_history_order = true;
            metadata.history_order = stripQuotes(value);
        } else if (key == "joint_order") {
            metadata.saw_known_field = metadata.has_joint_order = true;
            if (value.empty()) {
                active_sequence = key;
            } else if (!parseStringList(value, metadata.joint_order)) {
                metadata.joint_order = {stripQuotes(value)};
            }
        } else if (key == "action_scale") {
            metadata.saw_known_field = metadata.has_action_scale = true;
            if (value.empty()) {
                active_sequence = key;
            } else {
                std::string complete_value = value;
                while (complete_value.find(']') == std::string::npos &&
                       std::getline(stream, line)) {
                    ++line_number;
                    const auto continuation_comment = line.find('#');
                    if (continuation_comment != std::string::npos) {
                        line.erase(continuation_comment);
                    }
                    complete_value += " " + trim(std::move(line));
                }
                if (!parseFloatList(complete_value, metadata.action_scale)) {
                    error = "invalid action_scale in metadata line " +
                            std::to_string(line_number);
                    return false;
                }
            }
        } else if (key == "model_sha256") {
            metadata.saw_known_field = metadata.has_model_sha256 = true;
            metadata.model_sha256 = stripQuotes(value);
            std::transform(metadata.model_sha256.begin(),
                           metadata.model_sha256.end(),
                           metadata.model_sha256.begin(),
                           [](const unsigned char character) {
                               return static_cast<char>(std::tolower(character));
                           });
            if (metadata.model_sha256.size() != 64U ||
                !std::all_of(metadata.model_sha256.begin(),
                             metadata.model_sha256.end(),
                             [](const unsigned char character) {
                                 return std::isxdigit(character) != 0;
                             })) {
                error = "invalid model hash in metadata line " +
                        std::to_string(line_number);
                return false;
            }
        } else if (key == "source_onnx_input_dtype") {
            metadata.saw_known_field = true;
            metadata.has_source_onnx_input_dtype = parseFloatingTensorType(
                value, metadata.source_onnx_input_dtype);
            if (!metadata.has_source_onnx_input_dtype) {
                error = "invalid source_onnx_input_dtype in metadata line " +
                        std::to_string(line_number);
                return false;
            }
        } else if (key == "source_onnx_output_dtype") {
            metadata.saw_known_field = true;
            metadata.has_source_onnx_output_dtype = parseFloatingTensorType(
                value, metadata.source_onnx_output_dtype);
            if (!metadata.has_source_onnx_output_dtype) {
                error = "invalid source_onnx_output_dtype in metadata line " +
                        std::to_string(line_number);
                return false;
            }
        } else if (key == "rknn_input_dtype") {
            metadata.saw_known_field = true;
            metadata.has_rknn_input_dtype = parseFloatingTensorType(
                value, metadata.rknn_input_dtype);
            if (!metadata.has_rknn_input_dtype) {
                error = "invalid rknn_input_dtype in metadata line " +
                        std::to_string(line_number);
                return false;
            }
        } else if (key == "rknn_output_dtype") {
            metadata.saw_known_field = true;
            metadata.has_rknn_output_dtype = parseFloatingTensorType(
                value, metadata.rknn_output_dtype);
            if (!metadata.has_rknn_output_dtype) {
                error = "invalid rknn_output_dtype in metadata line " +
                        std::to_string(line_number);
                return false;
            }
        } else if (key == "contract_version") {
            metadata.saw_known_field = true;
        }
    }

    if (!metadata.saw_known_field) {
        error = "metadata contains no recognized contract fields";
        return false;
    }
    return true;
}

bool validateMetadata(const std::string& path,
                      const std::string& model_path,
                      const ModelTensorContract& contract,
                      const PolicyProfile* profile,
                      std::string& error)
{
    MetadataRequirements metadata;
    if (!parseMetadata(path, metadata, error)) {
        return false;
    }

    if (profile != nullptr &&
        (!metadata.has_input_name || !metadata.has_output_name ||
         !metadata.has_input_shape || !metadata.has_output_shape ||
         !metadata.has_single_observation_size ||
         !metadata.has_history_length || !metadata.has_action_size ||
         !metadata.has_history_order || !metadata.has_joint_order ||
         !metadata.has_action_scale || !metadata.has_model_sha256 ||
         !metadata.has_source_onnx_input_dtype ||
         !metadata.has_source_onnx_output_dtype ||
         !metadata.has_rknn_input_dtype ||
         !metadata.has_rknn_output_dtype)) {
        error = "metadata is missing a required policy contract field";
        return false;
    }
    if (metadata.has_source_onnx_input_dtype &&
        metadata.source_onnx_input_dtype != TensorType::Float32) {
        error = "metadata source_onnx_input_dtype must be float32";
        return false;
    }
    if (metadata.has_source_onnx_output_dtype &&
        metadata.source_onnx_output_dtype != TensorType::Float32) {
        error = "metadata source_onnx_output_dtype must be float32";
        return false;
    }
    if (metadata.has_rknn_input_dtype &&
        metadata.rknn_input_dtype != contract.input.type) {
        error = "metadata rknn_input_dtype does not match model tensor type";
        return false;
    }
    if (metadata.has_rknn_output_dtype &&
        metadata.rknn_output_dtype != contract.output.type) {
        error = "metadata rknn_output_dtype does not match model tensor type";
        return false;
    }
    if (metadata.has_model_sha256) {
        std::string actual_sha256;
        if (!fileSha256(model_path, actual_sha256, error)) {
            return false;
        }
        if (actual_sha256 != metadata.model_sha256) {
            error = "metadata model hash does not match policy artifact";
            return false;
        }
    }
    if (metadata.has_input_name && metadata.input_name != contract.input.name) {
        error = "metadata input_name does not match model tensor name";
        return false;
    }
    if (metadata.has_output_name &&
        metadata.output_name != contract.output.name) {
        error = "metadata output_name does not match model tensor name";
        return false;
    }
    if (metadata.has_input_shape && metadata.input_shape != contract.input.dimensions) {
        error = "metadata input_shape does not match model tensor shape";
        return false;
    }
    if (metadata.has_output_shape &&
        metadata.output_shape != contract.output.dimensions) {
        error = "metadata output_shape does not match model tensor shape";
        return false;
    }
    const std::size_t expected_single_observation_size =
        profile == nullptr ? kSingleObservationSize
                           : profile->single_observation_size;
    const std::size_t expected_history_length =
        profile == nullptr ? kHistoryLength : profile->history_length;
    const std::size_t expected_action_size =
        profile == nullptr ? kActionSize : profile->action_size;
    if (metadata.has_single_observation_size &&
        metadata.single_observation_size != expected_single_observation_size) {
        error = "metadata single_observation_size does not match policy profile";
        return false;
    }
    if (metadata.has_history_length &&
        metadata.history_length != expected_history_length) {
        error = "metadata history_length does not match policy profile";
        return false;
    }
    if (metadata.has_action_size &&
        metadata.action_size != expected_action_size) {
        error = "metadata action_size does not match policy profile";
        return false;
    }
    if (metadata.has_history_order) {
        if (profile != nullptr) {
            if (metadata.history_order !=
                historyOrderName(profile->history_order)) {
                error = "metadata history_order does not match policy profile";
                return false;
            }
        } else if (metadata.history_order != "current_first" &&
                   metadata.history_order != "current-first" &&
                   metadata.history_order != "frame_major_current_first") {
            error = "metadata history_order is not current-first";
            return false;
        }
    }
    if (profile != nullptr) {
        if (metadata.input_name != profile->input_name ||
            metadata.output_name != profile->output_name ||
            metadata.input_shape != profile->input_shape ||
            metadata.output_shape != profile->output_shape) {
            error = "metadata tensor contract does not match policy profile";
            return false;
        }
        if (metadata.joint_order.size() != profile->joint_order.size() ||
            !std::equal(metadata.joint_order.begin(),
                        metadata.joint_order.end(),
                        profile->joint_order.begin())) {
            error = "metadata joint_order does not match policy profile";
            return false;
        }
        if (metadata.action_scale.size() != profile->action_scale.size() ||
            !std::equal(metadata.action_scale.begin(),
                        metadata.action_scale.end(),
                        profile->action_scale.begin())) {
            error = "metadata action_scale does not match policy profile";
            return false;
        }
    } else {
        if (metadata.has_joint_order &&
            (metadata.joint_order.size() != kExpectedJointOrder.size() ||
             !std::equal(metadata.joint_order.begin(),
                         metadata.joint_order.end(),
                         kExpectedJointOrder.begin()))) {
            error = "metadata joint_order does not match policy contract";
            return false;
        }
        if (metadata.has_action_scale &&
            (metadata.action_scale.size() != kActionScale.size() ||
             !std::equal(metadata.action_scale.begin(),
                         metadata.action_scale.end(),
                         kActionScale.begin()))) {
            error = "metadata action_scale does not match policy contract";
            return false;
        }
    }
    return true;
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
        static_assert(RknnHostIoContract::input_buffer_type ==
                      TensorType::Float32,
                      "RKNN input type must describe the float host buffer");
        rknn_input_data.pass_through =
            RknnHostIoContract::input_pass_through ? 1U : 0U;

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
        output.want_float = RknnHostIoContract::output_want_float ? 1U : 0U;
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

#else

class DisabledBackend final : public IPolicyBackend
{
public:
    bool load(const std::string&, ModelTensorContract&, std::string& error) override
    {
        error =
            "RKNN backend is disabled; build quadruped_policy with "
            "-DQUADRUPED_POLICY_USE_RKNN=ON on the ARM target";
        return false;
    }

    bool infer(const PolicyInput&, Action&, std::string& error) override
    {
        error = "RKNN backend is disabled";
        return false;
    }

    void unload() noexcept override {}
};

#endif

}  // namespace

std::unique_ptr<IPolicyBackend> makeDefaultPolicyBackend()
{
#if defined(QUADRUPED_POLICY_USE_RKNN) && QUADRUPED_POLICY_USE_RKNN
    return std::make_unique<RknnBackend>();
#else
    return std::make_unique<DisabledBackend>();
#endif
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

bool RknnPolicyRunner::validateContract(const ModelTensorContract& contract,
                                        std::string* error)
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
    const std::vector<std::uint32_t> expected_input = {
        1U, static_cast<std::uint32_t>(kPolicyInputSize)};
    const std::vector<std::uint32_t> expected_output = {
        1U, static_cast<std::uint32_t>(kActionSize)};
    if (contract.input.dimensions != expected_input) {
        setError(error, "policy input shape must be [1,282]");
        return false;
    }
    if (contract.output.dimensions != expected_output) {
        setError(error, "policy output shape must be [1,12]");
        return false;
    }
    if (contract.input.element_count != 0 &&
        contract.input.element_count != kPolicyInputSize) {
        setError(error, "policy input element count must be 282");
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
    if (!validateContract(contract, error)) {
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
    setError(error, std::string());
    return true;
}

bool RknnPolicyRunner::load(const std::string& model_path,
                            const std::string& metadata_path,
                            std::string* error)
{
    return loadImpl(model_path, metadata_path, nullptr, error);
}

bool RknnPolicyRunner::load(const std::string& model_path,
                            const std::string& metadata_path,
                            const PolicyProfile& profile,
                            std::string* error)
{
    return loadImpl(model_path, metadata_path, &profile, error);
}

bool RknnPolicyRunner::loadImpl(const std::string& model_path,
                                const std::string& metadata_path,
                                const PolicyProfile* profile,
                                std::string* error)
{
    ready_ = false;
    contract_ = ModelTensorContract{};
    last_error_.clear();
    model_sha256_.clear();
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
        profile == nullptr ? validateContract(contract_, &contract_error)
                           : validateContract(contract_, *profile,
                                              &contract_error);
    if (!valid_contract) {
        last_error_ = contract_error;
        backend_->unload();
        setError(error, last_error_);
        return false;
    }

    if (!metadata_path.empty()) {
        std::string metadata_error;
        if (!validateMetadata(metadata_path, model_path, contract_, profile,
                              metadata_error)) {
            last_error_ = metadata_error;
            backend_->unload();
            setError(error, last_error_);
            return false;
        }
    }

    // Computed unconditionally, not only when metadata pins the hash, so the
    // loaded policy identity is always available to runtime diagnostics.
    std::string hash_error;
    if (!fileSha256(model_path, model_sha256_, hash_error)) {
        last_error_ = hash_error.empty() ? "policy hash failed" : hash_error;
        model_sha256_.clear();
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

}  // namespace quadruped_policy

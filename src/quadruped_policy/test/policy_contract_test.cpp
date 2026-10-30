#include <cstdio>
#include <unistd.h>
#include <filesystem>
#include <fstream>
#include <limits>
#include <memory>
#include <string>
#include <sstream>
#include <stdexcept>
#include <vector>

#include <gtest/gtest.h>

#include "quadruped_policy/rknn_policy_runner.h"

namespace quadruped_policy
{
namespace
{

ModelTensorContract validContract()
{
    ModelTensorContract contract;
    contract.input_count = 1;
    contract.output_count = 1;
    contract.input.name = kExpectedInputName;
    contract.input.type = TensorType::Float16;
    contract.input.dimensions = {1U, 282U};
    contract.input.element_count = 282U;
    contract.output.name = kExpectedOutputName;
    contract.output.type = TensorType::Float16;
    contract.output.dimensions = {1U, 12U};
    contract.output.element_count = 12U;
    return contract;
}

PolicyProfile validProfile()
{
    PolicyProfile profile;
    profile.contract_version = 1U;
    profile.policy_name = "himloco";
    profile.input_name = kExpectedInputName;
    profile.output_name = kExpectedOutputName;
    profile.input_shape = {1U, 282U};
    profile.output_shape = {1U, 12U};
    profile.single_observation_size = 47U;
    profile.history_length = 6U;
    profile.action_size = 12U;
    profile.history_order = HistoryOrder::FrameMajorCurrentFirst;
    profile.observation_terms = {
        "base_ang_vel", "projected_gravity", "command", "phase",
        "joint_pos_rel", "joint_vel", "last_action",
    };
    profile.joint_order = {{
        "FL_hip_joint", "FL_thigh_joint", "FL_calf_joint",
        "FR_hip_joint", "FR_thigh_joint", "FR_calf_joint",
        "RL_hip_joint", "RL_thigh_joint", "RL_calf_joint",
        "RR_hip_joint", "RR_thigh_joint", "RR_calf_joint",
    }};
    profile.default_joint_position = kDefaultJointPosition;
    profile.action_scale = {0.25F, 0.5F, 0.5F, 0.25F, 0.5F, 0.5F,
                            0.25F, 0.5F, 0.5F, 0.25F, 0.5F, 0.5F};
    profile.phase_period_seconds = kPhasePeriodSeconds;
    profile.moving_command_threshold = kMovingCommandThreshold;
    return profile;
}

void writeStrictMetadata(const std::string& path,
                         const std::string& source_input_dtype,
                         const std::string& source_output_dtype,
                         const std::string& rknn_input_dtype,
                         const std::string& rknn_output_dtype)
{
    std::ofstream metadata(path);
    ASSERT_TRUE(metadata.good());
    metadata
        << "contract_version: 1\n"
        << "input_name: obs_history\n"
        << "output_name: actions\n"
        << "input_shape: [1, 282]\n"
        << "output_shape: [1, 12]\n"
        << "source_onnx_input_dtype: " << source_input_dtype << "\n"
        << "source_onnx_output_dtype: " << source_output_dtype << "\n"
        << "rknn_input_dtype: " << rknn_input_dtype << "\n"
        << "rknn_output_dtype: " << rknn_output_dtype << "\n"
        << "single_observation_size: 47\n"
        << "history_length: 6\n"
        << "history_order: frame_major_current_first\n"
        << "action_size: 12\n"
        << "joint_order: [FL_hip_joint, FL_thigh_joint, FL_calf_joint, "
           "FR_hip_joint, FR_thigh_joint, FR_calf_joint, RL_hip_joint, "
           "RL_thigh_joint, RL_calf_joint, RR_hip_joint, RR_thigh_joint, "
           "RR_calf_joint]\n"
        << "action_scale: [0.25, 0.5, 0.5, 0.25, 0.5, 0.5, 0.25, "
           "0.5, 0.5, 0.25, 0.5, 0.5]\n"
        << "model_sha256: "
           "e3b0c44298fc1c149afbf4c8996fb92427ae41e4649b934ca495991b7852b855\n";
}

struct FakeModel {
    std::string path;
    FakeModel() {
        char name[] = "/tmp/quadruped_policy_fake_XXXXXX";
        int fd = mkstemp(name);
        if (fd < 0) throw std::runtime_error("cannot create fake model fixture");
        close(fd);
        path = name;
    }
    ~FakeModel() { std::remove(path.c_str()); }
};
const std::string& fakeModelPath() {
    static const FakeModel model;
    return model.path;
}
void writeMetadataOverride(const std::string& path, const std::string& changes) {
    writeStrictMetadata(path, "float32", "float32", "float16", "float16");
    std::ifstream source(path);
    std::string content((std::istreambuf_iterator<char>(source)), {});
    source.close();
    std::istringstream overrides(changes);
    std::string line;
    while (std::getline(overrides, line)) {
        auto colon = line.find(':');
        if (colon == std::string::npos) continue;
        auto start = content.find(line.substr(0, colon + 1));
        if (start == std::string::npos) throw std::runtime_error("unknown test metadata key");
        auto end = content.find('\n', start);
        content.replace(start, end - start, line);
    }
    std::ofstream target(path);
    target << content;
}

class FakeBackend final : public IPolicyBackend
{
public:
    explicit FakeBackend(ModelTensorContract contract,
                         bool finite_output = true)
        : contract_(std::move(contract)), finite_output_(finite_output)
    {
    }

    bool load(const std::string&,
              ModelTensorContract& contract,
              std::string&) override
    {
        contract = contract_;
        loaded_ = true;
        return true;
    }

    bool infer(const PolicyInput& input,
               Action& action,
               std::string&) override
    {
        if (!loaded_) {
            return false;
        }
        action.fill(input[0]);
        if (!finite_output_) {
            action[4] = std::numeric_limits<float>::quiet_NaN();
        }
        return true;
    }

    void unload() noexcept override { loaded_ = false; }

    const char* name() const noexcept override { return "test"; }

private:
    ModelTensorContract contract_;
    bool finite_output_;
    bool loaded_{false};
};

PolicyInput finiteInput()
{
    PolicyInput input{};
    input.fill(0.25F);
    return input;
}

std::filesystem::path repositoryPolicyConfig()
{
    const std::filesystem::path source_path =
        std::filesystem::absolute(std::filesystem::path(__FILE__));
    return source_path.parent_path()       // 测试目录。
        .parent_path()                     // quadruped_policy 包目录。
        .parent_path()                     // 源码目录。
        .parent_path()                     // 仓库根目录。
        / "robot" / "ri_4530" / "policy" / "locomotion" / "config.yaml";
}

}  // 命名空间结束。

TEST(PolicyProfileTest, LoadsTheRepositoryProfileAndPinsEveryRuntimeField)
{
    PolicyProfile profile;
    std::string error;
    ASSERT_TRUE(PolicyProfile::load(repositoryPolicyConfig().string(),
                                    "himloco", profile, &error))
        << error;

    EXPECT_EQ(profile.contract_version, 1U);
    EXPECT_EQ(profile.input_name, kExpectedInputName);
    EXPECT_EQ(profile.output_name, kExpectedOutputName);
    EXPECT_EQ(profile.input_shape,
              (std::vector<std::uint32_t>{1U, 282U}));
    EXPECT_EQ(profile.output_shape,
              (std::vector<std::uint32_t>{1U, 12U}));
    EXPECT_EQ(profile.single_observation_size, kSingleObservationSize);
    EXPECT_EQ(profile.history_length, kHistoryLength);
    EXPECT_EQ(profile.action_size, kActionSize);
    EXPECT_EQ(profile.history_order, HistoryOrder::FrameMajorCurrentFirst);
    EXPECT_EQ(profile.default_joint_position, kDefaultJointPosition);
    EXPECT_EQ(profile.action_scale, validProfile().action_scale);
    EXPECT_FLOAT_EQ(profile.phase_period_seconds, kPhasePeriodSeconds);
    EXPECT_FLOAT_EQ(profile.moving_command_threshold,
                    kMovingCommandThreshold);
}

TEST(PolicyProfileTest, RejectsRequestedNameMismatchWithoutPublishingPartialData)
{
    PolicyProfile profile = validProfile();
    const PolicyProfile before = profile;
    std::string error;

    EXPECT_FALSE(PolicyProfile::load(repositoryPolicyConfig().string(),
                                     "another_policy", profile, &error));
    EXPECT_NE(error.find("does not match"), std::string::npos);
    EXPECT_EQ(profile.policy_name, before.policy_name);
    EXPECT_EQ(profile.input_shape, before.input_shape);
    EXPECT_EQ(profile.history_order, before.history_order);
    EXPECT_EQ(profile.action_scale, before.action_scale);
}

TEST(PolicyContractTest, AcceptsFloat16RknnContractAndUsesRuntimeConversion)
{
    RknnPolicyRunner runner(
        std::make_unique<FakeBackend>(validContract()));
    std::string error;
    EXPECT_TRUE(runner.load(fakeModelPath(), validProfile(), &error)) << error;
    EXPECT_TRUE(runner.ready());
    EXPECT_EQ(runner.contract().input.dimensions,
              (std::vector<std::uint32_t>{1U, 282U}));

    Action action{};
    EXPECT_TRUE(runner.tryInfer(finiteInput(), action, &error)) << error;
    EXPECT_FLOAT_EQ(action[0], 0.25F);
    EXPECT_FLOAT_EQ(action[11], 0.25F);

    EXPECT_EQ(RknnHostIoContract::input_buffer_type, TensorType::Float32);
    EXPECT_FALSE(RknnHostIoContract::input_pass_through);
    EXPECT_TRUE(RknnHostIoContract::output_want_float);
}

TEST(PolicyContractTest, RejectsWrongTensorCountShapeAndType)
{
    const auto expectRejected = [](ModelTensorContract contract) {
        RknnPolicyRunner runner(
            std::make_unique<FakeBackend>(std::move(contract)));
        std::string error;
        EXPECT_FALSE(runner.load(fakeModelPath(), validProfile(), &error));
        EXPECT_FALSE(runner.ready());
        EXPECT_FALSE(error.empty());
    };

    {
        auto contract = validContract();
        contract.input_count = 2;
        expectRejected(std::move(contract));
    }
    {
        auto contract = validContract();
        contract.input.dimensions = {1U, 270U};
        expectRejected(std::move(contract));
    }
    {
        auto contract = validContract();
        contract.output.type = TensorType::Int8;
        expectRejected(std::move(contract));
    }
}

TEST(PolicyContractTest, UsesPerJointActionScaleWithoutNormalization)
{
    Action action{};
    action.fill(1.0F);
    const JointArray target = actionToJointPosition(action, validProfile().default_joint_position,
                                                     validProfile().action_scale);
    EXPECT_FLOAT_EQ(target[0], 0.25F);
    EXPECT_FLOAT_EQ(target[1], 1.4F);
    EXPECT_FLOAT_EQ(target[2], -1.3F);
    EXPECT_FLOAT_EQ(target[11], -1.3F);
}

TEST(PolicyContractTest, DefaultBackendIsExplicitlyUnavailableWithoutRknn)
{
#if defined(QUADRUPED_POLICY_USE_RKNN) && QUADRUPED_POLICY_USE_RKNN
    GTEST_SKIP() << "The test host has the RKNN backend enabled";
#else
    RknnPolicyRunner runner;
    std::string error;
    EXPECT_FALSE(runner.load("missing.rknn", validProfile(), &error));
    EXPECT_NE(error.find("RKNN"), std::string::npos);
#endif
}

}  // 命名空间结束：quadruped_policy

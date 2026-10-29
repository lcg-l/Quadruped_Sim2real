#ifndef QUADRUPED_POLICY_RKNN_POLICY_RUNNER_H_
#define QUADRUPED_POLICY_RKNN_POLICY_RUNNER_H_

#include <memory>
#include <string>

#include "quadruped_policy/policy_profile.h"
#include "quadruped_policy/policy_types.h"

namespace quadruped_policy
{

class IPolicyBackend;

class RknnPolicyRunner
{
public:
    RknnPolicyRunner();
    ~RknnPolicyRunner();

    RknnPolicyRunner(const RknnPolicyRunner&) = delete;
    RknnPolicyRunner& operator=(const RknnPolicyRunner&) = delete;
    RknnPolicyRunner(RknnPolicyRunner&&) noexcept;
    RknnPolicyRunner& operator=(RknnPolicyRunner&&) noexcept;

    // 运行时只检查 RKNN 实际张量是否能连接到固定策略接口。
    bool load(const std::string& model_path,
              const PolicyProfile& profile,
              std::string* error = nullptr);

    bool tryInfer(const PolicyInput& input,
                  Action& action,
                  std::string* error = nullptr);

    // 供希望通过异常处理失败的调用者使用的便捷接口。
    Action infer(const PolicyInput& input);

    bool ready() const noexcept { return ready_; }
    const ModelTensorContract& contract() const noexcept { return contract_; }
    const std::string& lastError() const noexcept { return last_error_; }

    static bool validateContract(const ModelTensorContract& contract,
                                 std::string* error = nullptr);
    static bool validateContract(const ModelTensorContract& contract,
                                 const PolicyProfile& profile,
                                 std::string* error = nullptr);

private:
    std::unique_ptr<IPolicyBackend> backend_;
    ModelTensorContract contract_{};
    bool ready_{false};
    std::string last_error_;
};

}  // 命名空间结束：quadruped_policy

#endif  // 头文件保护结束：QUADRUPED_POLICY_RKNN_POLICY_RUNNER_H_。

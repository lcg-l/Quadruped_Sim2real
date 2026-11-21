#ifndef QUADRUPED_POLICY_RKNN_POLICY_RUNNER_H_
#define QUADRUPED_POLICY_RKNN_POLICY_RUNNER_H_

#include <memory>
#include <string>

#include "quadruped_policy/policy_profile.h"
#include "quadruped_policy/policy_types.h"

namespace quadruped_policy
{

// 转换后的 RKNN 存储 float16 张量，部署进程使用 float32 观测和动作缓冲区。因此 RKNN 必须转换输入（pass_through=false），并返回 float32 输出。公开这些标志，便于主机测试在不链接 librknnrt 时验证 ARM 后端请求。
struct RknnHostIoContract
{
    static constexpr TensorType input_buffer_type = TensorType::Float32;
    static constexpr bool input_pass_through = false;
    static constexpr bool output_want_float = true;
};

// 通过小型后端接口隔离 RKNN 符号，避免出现在公共头文件中。ARM 构建由 CMake 选择生产实现；测试可注入替身，不依赖仅适用于 ARM 的 RKNN 动态库。
class IPolicyBackend
{
public:
    virtual ~IPolicyBackend() = default;

    virtual bool load(const std::string& model_path,
                      ModelTensorContract& contract,
                      std::string& error) = 0;
    virtual bool infer(const PolicyInput& input,
                       Action& action,
                       std::string& error) = 0;
    virtual void unload() noexcept = 0;

    virtual const char* name() const noexcept = 0;
};

class RknnPolicyRunner
{
public:
    explicit RknnPolicyRunner(std::unique_ptr<IPolicyBackend> backend = nullptr);
    ~RknnPolicyRunner();

    RknnPolicyRunner(const RknnPolicyRunner&) = delete;
    RknnPolicyRunner& operator=(const RknnPolicyRunner&) = delete;
    RknnPolicyRunner(RknnPolicyRunner&&) noexcept;
    RknnPolicyRunner& operator=(RknnPolicyRunner&&) noexcept;

// 运行时检查所选后端的实际张量是否能连接到策略 profile 接口。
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
    const char* backendName() const noexcept;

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

// 供测试和需要报告所选实现的下游集成使用。默认后端保持 NPU/RKNN；部署入口可按参数选择 CPU/ONNX。
std::unique_ptr<IPolicyBackend> makeDefaultPolicyBackend();
std::unique_ptr<IPolicyBackend> makePolicyBackend(const std::string& backend);

}  // 命名空间结束：quadruped_policy

#endif  // 头文件保护结束：QUADRUPED_POLICY_RKNN_POLICY_RUNNER_H_。

#ifndef QUADRUPED_POLICY_RKNN_POLICY_RUNNER_H_
#define QUADRUPED_POLICY_RKNN_POLICY_RUNNER_H_

#include <memory>
#include <string>

#include "quadruped_policy/policy_profile.h"
#include "quadruped_policy/policy_types.h"

namespace quadruped_policy
{

// The converted RKNN stores float16 tensors, while the deployment process
// owns float32 observation/action buffers.  RKNN must therefore convert the
// input (pass_through=false) and return a float32 view of the output.  Keeping
// these flags in the public contract lets host-only tests verify the exact
// request used by the ARM backend without linking librknnrt.
struct RknnHostIoContract
{
    static constexpr TensorType input_buffer_type = TensorType::Float32;
    static constexpr bool input_pass_through = false;
    static constexpr bool output_want_float = true;
};

// A small backend seam keeps all RKNN symbols out of the public header.  The
// production implementation is selected by CMake on ARM; tests can inject a
// fake backend and therefore do not need the ARM-only RKNN shared library.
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

    // metadata_path is optional.  When supplied, recognized contract fields
    // are checked without introducing a yaml-cpp dependency into this pure
    // C++ package.
    bool load(const std::string& model_path,
              const std::string& metadata_path = std::string(),
              std::string* error = nullptr);

    // Strict runtime entry point. Besides the RKNN tensor type/shape checks,
    // this verifies tensor names and all metadata semantics against the
    // profile selected by policy_name/policy_config_path.
    bool load(const std::string& model_path,
              const std::string& metadata_path,
              const PolicyProfile& profile,
              std::string* error = nullptr);

    bool tryInfer(const PolicyInput& input,
                  Action& action,
                  std::string* error = nullptr);

    // Convenience API for callers that prefer exception-based failure.
    Action infer(const PolicyInput& input);

    bool ready() const noexcept { return ready_; }
    const ModelTensorContract& contract() const noexcept { return contract_; }
    const std::string& lastError() const noexcept { return last_error_; }

    // SHA256 of the loaded artifact, computed on every successful load so
    // downstream diagnostics can bind their records to the exact policy file.
    // Empty until load() succeeds.
    const std::string& modelSha256() const noexcept { return model_sha256_; }

    static bool validateContract(const ModelTensorContract& contract,
                                 std::string* error = nullptr);
    static bool validateContract(const ModelTensorContract& contract,
                                 const PolicyProfile& profile,
                                 std::string* error = nullptr);

private:
    bool loadImpl(const std::string& model_path,
                  const std::string& metadata_path,
                  const PolicyProfile* profile,
                  std::string* error);

    std::unique_ptr<IPolicyBackend> backend_;
    ModelTensorContract contract_{};
    bool ready_{false};
    std::string last_error_;
    std::string model_sha256_;
};

// Exposed for tests and for downstream integrations that need to report the
// selected implementation.  The default backend is RKNN on an enabled ARM
// build and a descriptive disabled backend elsewhere.
std::unique_ptr<IPolicyBackend> makeDefaultPolicyBackend();

}  // namespace quadruped_policy

#endif  // QUADRUPED_POLICY_RKNN_POLICY_RUNNER_H_

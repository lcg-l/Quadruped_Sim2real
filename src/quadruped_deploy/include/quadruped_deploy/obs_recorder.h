#ifndef QUADRUPED_DEPLOY_OBS_RECORDER_H_
#define QUADRUPED_DEPLOY_OBS_RECORDER_H_

#include <array>
#include <atomic>
#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

namespace quadruped_deploy
{

// 与 quadruped_policy 对应的固定大小策略输入约定。使用普通常量，以免依赖策略库或 RKNN，并可在没有模型时进行单元测试。
inline constexpr std::size_t kObsInputSize = 282U;
inline constexpr std::size_t kObsActionSize = 12U;
inline constexpr std::size_t kObsJointCount = 12U;

// 单个策略步，按内存布局原样写入磁盘。字段顺序保证自然对齐，并使目标设备和 x86 分析主机上的字节布局一致（均为小端）。
struct ObsRecord
{
    std::uint64_t record_index{0U};   // 由记录器赋值，不由调用者赋值。
    std::uint64_t generation{0U};     // 本步对应的 FSM 策略代数。
    std::uint32_t fsm_state{0U};      // quadruped_fsm::ControlState 的取值。
    std::uint32_t reserved{0U};       // 显式填充字段，写入零。
    double policy_time{0.0};          // 用于步态相位的已运行策略时间。
    double monotonic_time{0.0};       // 使用观测时的主机稳态时钟。
    double inference_ms{0.0};         // RKNN 推理耗时。
    std::array<float, kObsInputSize> policy_input{};    // 网络实际看到的完整输入。
    std::array<float, kObsActionSize> raw_action{};     // 网络输出。
    std::array<float, kObsActionSize> limited_action{}; // 安全限幅后的动作。
    std::array<float, kObsJointCount> joint_target{};   // 下发的关节目标。
};

inline constexpr std::size_t kObsRecordBytes =
    sizeof(std::uint64_t) * 2U + sizeof(std::uint32_t) * 2U + sizeof(double) * 3U +
    sizeof(float) * (kObsInputSize + kObsActionSize * 2U + kObsJointCount);

static_assert(sizeof(ObsRecord) == kObsRecordBytes,
              "ObsRecord must serialize without hidden padding");

// 将每个策略步追加到自描述二进制日志。
// 磁盘布局（所有整数为小端）：偏移 0 为 8 字节魔数 S2ROBS01；偏移 8 为 uint32 头长度 header_len；偏移 12 为包含来源和记录布局的 JSON 头；之后按写入顺序保存每条 kObsRecordBytes 字节的记录。文件末尾先写 JSON 尾部，再写占最后 4 字节的 uint32 尾部长度。
// 头部从前向后读取，因此长度在前；尾部从文件末尾定位，因此长度在后。进程被强制结束时可能没有尾部，读取器仍可恢复所有完整记录。参考读取器 tools/read_obs_log.py 会验证相同布局。
// 记录不能干扰实时控制循环，因此 record() 只向预分配环形缓冲区复制数据，不分配内存、不格式化、不访问文件系统。专用写线程负责取出并调用 write()。写入跟不上时，最旧待写记录计为丢弃，不阻塞调用者；写入失败则禁用记录器，不把错误传播到控制循环。
class ObsRecorder
{
public:
    struct Config
    {
        bool enabled{true};
        std::string save_path;                 // 例如 $HOME/sim2real_logs。
        double max_storage_gb{0.5};            // 观测日志目录的容量预算；0 表示完全不清理旧日志。
        double flush_interval_seconds{0.1};    // 空闲时写线程的唤醒间隔。
        std::size_t batch_size{64U};           // 繁忙时每次唤醒处理的记录数。
        std::size_t queue_capacity{4096U};     // 环形缓冲区槽位数（每条 1320 字节时约 5.4 MB）。
        double max_file_gb{0.0};               // 0 表示根据 max_storage_gb 推导。
    };

    // 解释和复现已记录观测所需的全部信息。
    struct Provenance
    {
        std::string policy_name;
        std::string model_path;
        std::string model_sha256;
        std::string config_path;
        std::string metadata_path;
        std::size_t history_length{0U};
        std::size_t single_observation_size{0U};
        std::size_t action_size{0U};
        std::string history_order;
        std::vector<float> action_scale;
        std::vector<float> default_joint_position;
    };

    struct Stats
    {
        std::uint64_t written{0U};        // 已成功交给文件写入的记录数。
        std::uint64_t dropped{0U};        // 因环形缓冲区满而丢失的记录数。
        std::uint64_t write_failures{0U}; // write() 调用失败次数。
        std::uint64_t enqueue_ns_max{0U}; // record() 的最大耗时。
        std::size_t queue_high_water{0U}; // 环形缓冲区历史最大深度。
        std::size_t queue_depth{0U};      // 当前等待写入的记录数。
        std::uint64_t bytes_written{0U};
        std::uint64_t integrity_rejected{0U}; // 被下方顺序门控拒绝的记录数。
    };

    // 写线程在写入文件前执行的序号检查。record_index 由记录器管理，因此接受的记录必须严格递增；其他情况（尤其是已取出并清空槽位中的零索引）会被拒绝，不得当作真实数据写入。丢弃记录留下的序号空洞仍满足严格递增。公开此接口便于直接测试约定。
    static bool acceptRecordIndex(bool& have_last, std::uint64_t& last,
                                  std::uint64_t candidate) noexcept;

    ObsRecorder() = default;
    ~ObsRecorder();

    ObsRecorder(const ObsRecorder&) = delete;
    ObsRecorder& operator=(const ObsRecorder&) = delete;

    // 创建会话文件并启动写线程。失败时返回 false 并设置 error；配置禁用时返回 true，且不创建文件。
    bool start(const Config& config, const Provenance& provenance,
               std::string* error = nullptr);

    // 停止写线程并写入文件尾部。可重复调用，也可在析构函数中安全调用。
    void stop() noexcept;

    // 高频路径：低开销、不分配内存、不抛出异常，也不等待 I/O。
    void record(const ObsRecord& record) noexcept;

    bool enabled() const noexcept { return enabled_; }
    bool started() const noexcept { return started_; }
    const std::string& path() const noexcept { return path_; }
    const std::string& lastError() const noexcept { return last_error_; }

    // 线程安全快照，控制循环可轮询用于报告。
    Stats stats() const;

    // 此记录器拥有的会话文件，包括主文件和所有分卷。
    std::vector<std::string> files() const;

private:
    void writerLoop() noexcept;
    bool openSessionFile(const std::string& path, std::string* error);
    bool writeHeader(std::string* error);
    bool writeFooter() noexcept;
    bool writeAll(const std::uint8_t* data, std::size_t size) noexcept;
    void setWriteFailure(const std::string& message) noexcept;
    void rollFileIfNeeded() noexcept;
    void pruneOldestSessions() noexcept;

    Config config_{};
    Provenance provenance_{};

    mutable std::mutex mutex_;
    std::condition_variable wake_;

    std::vector<ObsRecord> ring_;
    std::size_t ring_head_{0U};
    std::size_t ring_size_{0U};
    std::uint64_t next_index_{0U};

    std::thread writer_;
    bool running_{false};
    bool started_{false};
    bool enabled_{false};

    int fd_{-1};
    std::string path_;
    std::string base_path_;
    unsigned int part_{1U};
    std::uint64_t session_bytes_limit_{0U};
    std::string last_error_;
    std::vector<std::string> files_;

    // 由写线程维护，使用原子变量保证控制循环读取快照时没有竞态。
    std::atomic<std::uint64_t> bytes_written_{0U};
    std::atomic<std::uint64_t> written_{0U};
    std::atomic<std::uint64_t> write_failures_{0U};
    std::atomic<std::uint64_t> integrity_rejected_{0U};
    std::atomic<bool> io_failed_{false};

    // 仅供写线程使用的序号门控状态。
    bool have_last_index_{false};
    std::uint64_t last_written_index_{0U};

    // 由控制循环维护，在 mutex_ 保护下修改。
    std::uint64_t dropped_{0U};
    std::uint64_t enqueue_ns_max_{0U};
    std::size_t queue_high_water_{0U};
};

}  // 命名空间结束：quadruped_deploy

#endif  // 头文件保护结束：QUADRUPED_DEPLOY_OBS_RECORDER_H_。

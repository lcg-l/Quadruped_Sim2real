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

// Fixed-size actor input contract mirrored from quadruped_policy.  Kept as
// plain constants so this unit stays free of policy/RKNN dependencies and can
// be unit tested without a model.
inline constexpr std::size_t kObsInputSize = 282U;
inline constexpr std::size_t kObsActionSize = 12U;
inline constexpr std::size_t kObsJointCount = 12U;

// One policy step, written verbatim to disk.  Field order is chosen so every
// member is naturally aligned and the layout is byte-identical on the target
// and on an x86 analysis host (both little-endian).
struct ObsRecord
{
    std::uint64_t record_index{0U};   // assigned by the recorder, not the caller
    std::uint64_t generation{0U};     // FSM policy generation at this step
    std::uint32_t fsm_state{0U};      // quadruped_fsm::ControlState value
    std::uint32_t reserved{0U};       // explicit padding, written as zero
    double policy_time{0.0};          // elapsed policy clock used for gait phase
    double monotonic_time{0.0};       // host steady clock at observation use
    double inference_ms{0.0};         // RKNN inference duration
    std::array<float, kObsInputSize> policy_input{};    // exactly what the net saw
    std::array<float, kObsActionSize> raw_action{};     // network output
    std::array<float, kObsActionSize> limited_action{}; // after the safety limiter
    std::array<float, kObsJointCount> joint_target{};   // commanded joint target
};

inline constexpr std::size_t kObsRecordBytes =
    sizeof(std::uint64_t) * 2U + sizeof(std::uint32_t) * 2U + sizeof(double) * 3U +
    sizeof(float) * (kObsInputSize + kObsActionSize * 2U + kObsJointCount);

static_assert(sizeof(ObsRecord) == kObsRecordBytes,
              "ObsRecord must serialize without hidden padding");

// Appends every policy step to a self-describing binary log.
//
// On-disk layout (all integers little-endian):
//
//     offset 0        magic        8 bytes, "S2ROBS01"
//     offset 8        header_len   uint32
//     offset 12       header       JSON, provenance + record layout
//     ...             records      kObsRecordBytes each, in write order
//     end-4-n         footer       JSON, written on a clean shutdown only
//     end-4           footer_len   uint32
//
// The header carries its length first because it is read forwards; the footer
// carries its length last because it is located by seeking from the end.  A
// run killed before shutdown leaves no footer and the reader recovers every
// complete record.  tools/read_obs_log.py is the reference reader and asserts
// the same record layout.
//
// Recording must never disturb the real-time control loop, so record() only
// copies into a preallocated ring buffer: it performs no allocation, no
// formatting and no file system call.  A dedicated writer thread drains the
// ring and issues write() calls.  If the writer cannot keep up the oldest
// pending records are counted as dropped rather than blocking the caller, and
// a write failure disables the recorder instead of propagating to the loop.
class ObsRecorder
{
public:
    struct Config
    {
        bool enabled{true};
        std::string save_path;                 // e.g. $HOME/sim2real_logs
        double max_storage_gb{0.5};            // budget for the obs log directory;
                                               // 0 means no pruning at all
        double flush_interval_seconds{0.1};    // writer wake-up when idle
        std::size_t batch_size{64U};           // records per wake-up when busy
        std::size_t queue_capacity{4096U};     // ring slots (~5.4 MB at 1320 B)
        double max_file_gb{0.0};               // 0 derives from max_storage_gb
    };

    // Everything needed to interpret and reproduce the recorded observations.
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
        std::uint64_t written{0U};        // records durably handed to the file
        std::uint64_t dropped{0U};        // records lost because the ring was full
        std::uint64_t write_failures{0U}; // failed write() calls
        std::uint64_t enqueue_ns_max{0U}; // worst record() duration
        std::size_t queue_high_water{0U}; // deepest the ring ever got
        std::size_t queue_depth{0U};      // records waiting right now
        std::uint64_t bytes_written{0U};
        std::uint64_t integrity_rejected{0U}; // records refused by the gate below
    };

    // Sequence gate applied by the writer before anything reaches the file.
    // The recorder owns record_index, so accepted records are strictly
    // increasing; anything else (notably the index zero of a ring slot that was
    // drained and cleared) is refused rather than written as if it were real
    // data.  Dropped records leave gaps, which remain strictly increasing.
    // Public so the contract can be tested directly.
    static bool acceptRecordIndex(bool& have_last, std::uint64_t& last,
                                  std::uint64_t candidate) noexcept;

    ObsRecorder() = default;
    ~ObsRecorder();

    ObsRecorder(const ObsRecorder&) = delete;
    ObsRecorder& operator=(const ObsRecorder&) = delete;

    // Creates the session file and starts the writer thread.  Returns false and
    // sets error on failure; a disabled config returns true without a file.
    bool start(const Config& config, const Provenance& provenance,
               std::string* error = nullptr);

    // Stops the writer thread and finalizes the file with a footer.  Safe to
    // call repeatedly and from a destructor.
    void stop() noexcept;

    // Hot path.  Cheap, allocation free, never throws, never blocks on I/O.
    void record(const ObsRecord& record) noexcept;

    bool enabled() const noexcept { return enabled_; }
    bool started() const noexcept { return started_; }
    const std::string& path() const noexcept { return path_; }
    const std::string& lastError() const noexcept { return last_error_; }

    // Thread safe snapshot; may be polled from the control loop for reporting.
    Stats stats() const;

    // Session files this recorder owns (main file plus any rolled parts).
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

    // Writer-thread owned; atomics keep the control-loop snapshot race free.
    std::atomic<std::uint64_t> bytes_written_{0U};
    std::atomic<std::uint64_t> written_{0U};
    std::atomic<std::uint64_t> write_failures_{0U};
    std::atomic<std::uint64_t> integrity_rejected_{0U};
    std::atomic<bool> io_failed_{false};

    // Writer-thread only: sequence gate state.
    bool have_last_index_{false};
    std::uint64_t last_written_index_{0U};

    // Control-loop owned, mutated under mutex_.
    std::uint64_t dropped_{0U};
    std::uint64_t enqueue_ns_max_{0U};
    std::size_t queue_high_water_{0U};
};

}  // namespace quadruped_deploy

#endif  // QUADRUPED_DEPLOY_OBS_RECORDER_H_

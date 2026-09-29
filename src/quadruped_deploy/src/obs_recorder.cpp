#include "quadruped_deploy/obs_recorder.h"

#include <algorithm>
#include <cerrno>
#include <chrono>
#include <cstdio>
#include <cstring>
#include <ctime>
#include <dirent.h>
#include <fcntl.h>
#include <sys/stat.h>
#include <sys/types.h>
#include <unistd.h>

namespace quadruped_deploy
{

namespace
{

constexpr char kMagic[8] = {'S', '2', 'R', 'O', 'B', 'S', '0', '1'};
constexpr char kSchemaVersion[] = "1";
constexpr std::size_t kMaxJsonBytes = 64U * 1024U;

std::uint64_t monotonicNanoseconds() noexcept
{
    return static_cast<std::uint64_t>(
        std::chrono::duration_cast<std::chrono::nanoseconds>(
            std::chrono::steady_clock::now().time_since_epoch())
            .count());
}

std::string escapeJson(const std::string& value)
{
    std::string out;
    out.reserve(value.size() + 8U);
    for (const char raw : value) {
        const unsigned char character = static_cast<unsigned char>(raw);
        switch (character) {
        case '"':
            out += "\\\"";
            break;
        case '\\':
            out += "\\\\";
            break;
        case '\n':
            out += "\\n";
            break;
        case '\r':
            out += "\\r";
            break;
        case '\t':
            out += "\\t";
            break;
        default:
            if (character < 0x20U) {
                char buffer[8];
                std::snprintf(buffer, sizeof(buffer), "\\u%04x", character);
                out += buffer;
            } else {
                out += static_cast<char>(character);
            }
            break;
        }
    }
    return out;
}

std::string quoteJson(const std::string& value)
{
    return "\"" + escapeJson(value) + "\"";
}

std::string numberJson(double value)
{
    char buffer[40];
    std::snprintf(buffer, sizeof(buffer), "%.17g", value);
    return buffer;
}

std::string timestampSuffix()
{
    const std::time_t now = std::time(nullptr);
    std::tm local{};
    localtime_r(&now, &local);
    char buffer[32];
    std::strftime(buffer, sizeof(buffer), "%Y-%m-%d-%H-%M-%S", &local);
    return buffer;
}

bool ensureDirectory(const std::string& path, std::string* error)
{
    if (path.empty()) {
        *error = "obs log directory path is empty";
        return false;
    }
    std::string accumulated;
    std::size_t index = 0U;
    if (path[0] == '/') {
        accumulated = "/";
        index = 1U;
    }
    while (index <= path.size()) {
        const std::size_t next = path.find('/', index);
        const std::size_t end = next == std::string::npos ? path.size() : next;
        if (end > index) {
            accumulated += path.substr(index, end - index);
            if (::mkdir(accumulated.c_str(), 0755) != 0 && errno != EEXIST) {
                *error = "cannot create directory " + accumulated + ": " +
                         std::strerror(errno);
                return false;
            }
        }
        if (next == std::string::npos) {
            break;
        }
        accumulated += "/";
        index = next + 1U;
    }
    struct stat info
    {
    };
    if (::stat(path.c_str(), &info) != 0 || !S_ISDIR(info.st_mode)) {
        *error = "obs log path is not a directory: " + path;
        return false;
    }
    return true;
}

struct SessionFile
{
    std::string path;
    std::time_t modified{0};
    std::uint64_t size{0U};
};

std::vector<SessionFile> listSessionFiles(const std::string& directory)
{
    std::vector<SessionFile> files;
    DIR* handle = ::opendir(directory.c_str());
    if (handle == nullptr) {
        return files;
    }
    while (dirent* entry = ::readdir(handle)) {
        const std::string name = entry->d_name;
        if (name.size() < 7U || name.compare(name.size() - 7U, 7U, ".obslog") != 0) {
            continue;
        }
        const std::string full = directory + "/" + name;
        struct stat info
        {
        };
        if (::stat(full.c_str(), &info) != 0 || !S_ISREG(info.st_mode)) {
            continue;
        }
        SessionFile file;
        file.path = full;
        file.modified = info.st_mtime;
        file.size = static_cast<std::uint64_t>(info.st_size);
        files.push_back(std::move(file));
    }
    ::closedir(handle);
    std::sort(files.begin(), files.end(),
              [](const SessionFile& left, const SessionFile& right) {
                  if (left.modified != right.modified) {
                      return left.modified < right.modified;
                  }
                  return left.path < right.path;
              });
    return files;
}

void encodeRecord(const ObsRecord& record, std::uint8_t* out)
{
    std::memcpy(out, &record.record_index, sizeof(std::uint64_t));
    out += sizeof(std::uint64_t);
    std::memcpy(out, &record.generation, sizeof(std::uint64_t));
    out += sizeof(std::uint64_t);
    std::memcpy(out, &record.fsm_state, sizeof(std::uint32_t));
    out += sizeof(std::uint32_t);
    std::memcpy(out, &record.reserved, sizeof(std::uint32_t));
    out += sizeof(std::uint32_t);
    std::memcpy(out, &record.policy_time, sizeof(double));
    out += sizeof(double);
    std::memcpy(out, &record.monotonic_time, sizeof(double));
    out += sizeof(double);
    std::memcpy(out, &record.inference_ms, sizeof(double));
    out += sizeof(double);
    std::memcpy(out, record.policy_input.data(),
                sizeof(float) * record.policy_input.size());
    out += sizeof(float) * record.policy_input.size();
    std::memcpy(out, record.raw_action.data(),
                sizeof(float) * record.raw_action.size());
    out += sizeof(float) * record.raw_action.size();
    std::memcpy(out, record.limited_action.data(),
                sizeof(float) * record.limited_action.size());
    out += sizeof(float) * record.limited_action.size();
    std::memcpy(out, record.joint_target.data(),
                sizeof(float) * record.joint_target.size());
}

}  // namespace

ObsRecorder::~ObsRecorder()
{
    stop();
}

bool ObsRecorder::start(const Config& config, const Provenance& provenance,
                        std::string* error)
{
    stop();

    const auto fail = [error](const std::string& message) {
        if (error != nullptr) {
            *error = message;
        }
        return false;
    };

    config_ = config;
    provenance_ = provenance;
    last_error_.clear();
    enabled_ = config_.enabled;
    started_ = false;
    dropped_ = 0U;
    enqueue_ns_max_ = 0U;
    queue_high_water_ = 0U;
    written_.store(0U);
    write_failures_.store(0U);
    integrity_rejected_.store(0U);
    bytes_written_.store(0U);
    io_failed_.store(false);
    have_last_index_ = false;
    last_written_index_ = 0U;
    files_.clear();

    if (!enabled_) {
        return true;
    }
    if (config_.queue_capacity == 0U) {
        return fail("obs logging queue capacity must be positive");
    }
    if (config_.batch_size == 0U) {
        return fail("obs logging batch size must be positive");
    }
    if (config_.save_path.empty()) {
        return fail("obs logging save_path is empty");
    }

    const double budget_bytes =
        std::max(0.0, config_.max_storage_gb) * 1024.0 * 1024.0 * 1024.0;
    double file_limit_bytes = config_.max_file_gb * 1024.0 * 1024.0 * 1024.0;
    if (file_limit_bytes <= 0.0) {
        file_limit_bytes = budget_bytes > 0.0 ? budget_bytes / 2.0
                                              : 256.0 * 1024.0 * 1024.0;
        file_limit_bytes = std::max(file_limit_bytes, 32.0 * 1024.0 * 1024.0);
    }
    session_bytes_limit_ = static_cast<std::uint64_t>(file_limit_bytes);

    const std::string directory = config_.save_path + "/obs";
    std::string directory_error;
    if (!ensureDirectory(directory, &directory_error)) {
        last_error_ = directory_error;
        return fail(directory_error);
    }

    ring_.assign(config_.queue_capacity, ObsRecord{});
    ring_head_ = 0U;
    ring_size_ = 0U;
    next_index_ = 0U;
    part_ = 1U;
    path_.clear();
    base_path_ = directory + "/" + provenance_.policy_name + "-" +
                 timestampSuffix();

    // Make room before creating this session so a full disk cannot truncate it.
    pruneOldestSessions();

    if (!openSessionFile(base_path_ + ".obslog", error)) {
        return false;
    }
    std::string header_error;
    if (!writeHeader(&header_error)) {
        ::close(fd_);
        fd_ = -1;
        last_error_ = header_error;
        return fail(header_error);
    }

    started_ = true;
    running_ = true;
    writer_ = std::thread(&ObsRecorder::writerLoop, this);
    return true;
}

bool ObsRecorder::openSessionFile(const std::string& path, std::string* error)
{
    const int fd = ::open(path.c_str(), O_WRONLY | O_CREAT | O_TRUNC, 0644);
    if (fd < 0) {
        const std::string message =
            "cannot open obs log " + path + ": " + std::strerror(errno);
        last_error_ = message;
        if (error != nullptr) {
            *error = message;
        }
        return false;
    }
    fd_ = fd;
    path_ = path;
    bytes_written_.store(0U);
    std::lock_guard<std::mutex> lock(mutex_);
    files_.push_back(path);
    return true;
}

bool ObsRecorder::writeHeader(std::string* error)
{
    std::string header;
    header.reserve(1024U);
    header += "{";
    header += "\"schema_version\":" + quoteJson(kSchemaVersion);
    header += ",\"record_bytes\":" + std::to_string(kObsRecordBytes);
    header += ",\"input_size\":" + std::to_string(kObsInputSize);
    header += ",\"action_size\":" + std::to_string(kObsActionSize);
    header += ",\"joint_count\":" + std::to_string(kObsJointCount);
    header += ",\"history_length\":" +
              std::to_string(provenance_.history_length);
    header += ",\"single_observation_size\":" +
              std::to_string(provenance_.single_observation_size);
    header += ",\"policy_name\":" + quoteJson(provenance_.policy_name);
    header += ",\"history_order\":" + quoteJson(provenance_.history_order);
    header += ",\"model_path\":" + quoteJson(provenance_.model_path);
    header += ",\"model_sha256\":" + quoteJson(provenance_.model_sha256);
    header += ",\"config_path\":" + quoteJson(provenance_.config_path);
    header += ",\"metadata_path\":" + quoteJson(provenance_.metadata_path);
    header += ",\"started_unix_time\":" +
              numberJson(static_cast<double>(std::time(nullptr)));

    header += ",\"action_scale\":[";
    for (std::size_t i = 0U; i < provenance_.action_scale.size(); ++i) {
        header += (i == 0U ? "" : ",") +
                  numberJson(static_cast<double>(provenance_.action_scale[i]));
    }
    header += "]";
    header += ",\"default_joint_position\":[";
    for (std::size_t i = 0U; i < provenance_.default_joint_position.size(); ++i) {
        header += (i == 0U ? "" : ",") +
                  numberJson(static_cast<double>(
                      provenance_.default_joint_position[i]));
    }
    header += "]";
    header += "}";

    if (header.size() > kMaxJsonBytes) {
        if (error != nullptr) {
            *error = "obs log header exceeds the size limit";
        }
        return false;
    }
    const std::uint32_t length = static_cast<std::uint32_t>(header.size());

    std::string block;
    block.reserve(12U + header.size());
    block.append(kMagic, sizeof(kMagic));
    block.append(reinterpret_cast<const char*>(&length), sizeof(length));
    block.append(header);
    if (!writeAll(reinterpret_cast<const std::uint8_t*>(block.data()),
                  block.size())) {
        if (error != nullptr) {
            *error = "cannot write obs log header: " + last_error_;
        }
        return false;
    }
    return true;
}

bool ObsRecorder::writeFooter() noexcept
{
    if (fd_ < 0) {
        return false;
    }
    std::string footer;
    footer.reserve(256U);
    footer += "{";
    footer += "\"records\":" + std::to_string(written_.load());
    footer += ",\"dropped\":" + std::to_string(dropped_);
    footer += ",\"write_failures\":" + std::to_string(write_failures_.load());
    footer += ",\"bytes\":" + std::to_string(bytes_written_.load());
    footer += ",\"io_failed\":";
    footer += io_failed_.load() ? "true" : "false";
    footer += ",\"ended_unix_time\":" +
              numberJson(static_cast<double>(std::time(nullptr)));
    footer += "}";

    const std::uint32_t length = static_cast<std::uint32_t>(footer.size());
    std::string block;
    block.reserve(4U + footer.size());
    // Trailer layout: the JSON comes first and its length is the final four
    // bytes, so a reader can locate the footer by seeking from the end.
    block.append(footer);
    block.append(reinterpret_cast<const char*>(&length), sizeof(length));
    return writeAll(reinterpret_cast<const std::uint8_t*>(block.data()),
                    block.size());
}

bool ObsRecorder::writeAll(const std::uint8_t* data, std::size_t size) noexcept
{
    std::size_t offset = 0U;
    while (offset < size) {
        const ssize_t written =
            ::write(fd_, data + offset, static_cast<std::size_t>(size - offset));
        if (written < 0) {
            if (errno == EINTR) {
                continue;
            }
            setWriteFailure(std::string("obs log write failed: ") +
                            std::strerror(errno));
            return false;
        }
        if (written == 0) {
            break;
        }
        offset += static_cast<std::size_t>(written);
    }
    if (offset != size) {
        setWriteFailure("obs log write made no progress");
        return false;
    }
    bytes_written_.fetch_add(static_cast<std::uint64_t>(size));
    return true;
}

// Recorded for diagnostics only.  writeAll() never runs while mutex_ is held,
// so taking it here keeps last_error_ free of a data race with lastError().
void ObsRecorder::setWriteFailure(const std::string& message) noexcept
{
    write_failures_.fetch_add(1U);
    io_failed_.store(true);
    std::lock_guard<std::mutex> lock(mutex_);
    last_error_ = message;
}

void ObsRecorder::record(const ObsRecord& record) noexcept
{
    if (!enabled_ || !started_) {
        return;
    }
    const std::uint64_t entry = monotonicNanoseconds();
    bool notify = false;
    {
        std::lock_guard<std::mutex> lock(mutex_);
        if (!io_failed_.load()) {
            if (ring_size_ < ring_.size()) {
                const std::size_t tail = (ring_head_ + ring_size_) % ring_.size();
                ring_[tail] = record;
                // The recorder owns the sequence so it stays monotonic even if
                // the caller reuses one record struct every step.
                ring_[tail].record_index = next_index_++;
                ++ring_size_;
                queue_high_water_ = std::max(queue_high_water_, ring_size_);
                notify = ring_size_ >= config_.batch_size;
            } else {
                // Dropping is strictly preferable to stalling the control loop.
                ++dropped_;
            }
        }
        enqueue_ns_max_ = std::max(enqueue_ns_max_, monotonicNanoseconds() - entry);
    }
    if (notify) {
        wake_.notify_one();
    }
}

bool ObsRecorder::acceptRecordIndex(bool& have_last, std::uint64_t& last,
                                    std::uint64_t candidate) noexcept
{
    if (have_last && candidate <= last) {
        return false;
    }
    have_last = true;
    last = candidate;
    return true;
}

void ObsRecorder::writerLoop() noexcept
{
    std::vector<std::uint8_t> buffer(config_.batch_size * kObsRecordBytes);
    std::vector<ObsRecord> batch(config_.batch_size);
    bool draining = false;

    const auto flushBatch = [this, &buffer, &batch](std::size_t count) {
        std::size_t kept = 0U;
        for (std::size_t i = 0U; i < count; ++i) {
            if (!acceptRecordIndex(have_last_index_, last_written_index_,
                                   batch[i].record_index)) {
                integrity_rejected_.fetch_add(1U);
                continue;
            }
            encodeRecord(batch[i], buffer.data() + kept * kObsRecordBytes);
            ++kept;
        }
        if (kept == 0U) {
            return true;
        }
        if (!writeAll(buffer.data(), kept * kObsRecordBytes)) {
            return false;
        }
        written_.fetch_add(static_cast<std::uint64_t>(kept));
        return true;
    };

    while (true) {
        std::size_t count = 0U;
        {
            std::unique_lock<std::mutex> lock(mutex_);
            if (!draining) {
                wake_.wait_for(
                    lock,
                    std::chrono::duration<double>(config_.flush_interval_seconds),
                    [this] {
                        return !running_ || ring_size_ >= config_.batch_size;
                    });
            }
            if (!running_) {
                draining = true;
            }
            count = std::min(ring_size_, batch.size());
            for (std::size_t i = 0U; i < count; ++i) {
                batch[i] = ring_[ring_head_];
                ring_[ring_head_] = ObsRecord{};
                ring_head_ = (ring_head_ + 1U) % ring_.size();
            }
            ring_size_ -= count;
        }

        if (count == 0U) {
            if (draining) {
                break;
            }
            continue;
        }

        if (io_failed_.load()) {
            // A broken file must not spin; account the drained records as lost.
            std::lock_guard<std::mutex> lock(mutex_);
            dropped_ += static_cast<std::uint64_t>(count);
            continue;
        }
        if (!flushBatch(count)) {
            std::lock_guard<std::mutex> lock(mutex_);
            dropped_ += static_cast<std::uint64_t>(count);
            continue;
        }
        if (session_bytes_limit_ > 0U &&
            bytes_written_.load() >= session_bytes_limit_) {
            rollFileIfNeeded();
        }
    }
}

void ObsRecorder::rollFileIfNeeded() noexcept
{
    const std::uint64_t file_limit =
        std::max<std::uint64_t>(session_bytes_limit_, 1U);
    if (bytes_written_.load() < file_limit) {
        return;
    }
    if (fd_ >= 0) {
        writeFooter();
        ::close(fd_);
        fd_ = -1;
    }
    ++part_;
    char suffix[16];
    std::snprintf(suffix, sizeof(suffix), ".part%02u", part_);
    const std::string next = base_path_ + suffix + ".obslog";
    std::string ignored;
    if (!openSessionFile(next, &ignored)) {
        io_failed_.store(true);
        return;
    }
    std::string header_error;
    if (!writeHeader(&header_error)) {
        io_failed_.store(true);
        return;
    }
    pruneOldestSessions();
}

void ObsRecorder::pruneOldestSessions() noexcept
{
    if (config_.max_storage_gb <= 0.0) {
        return;
    }
    const std::uint64_t budget = static_cast<std::uint64_t>(
        config_.max_storage_gb * 1024.0 * 1024.0 * 1024.0);
    if (budget == 0U) {
        return;
    }
    const std::string directory = config_.save_path + "/obs";
    std::vector<SessionFile> files = listSessionFiles(directory);
    std::uint64_t total = 0U;
    for (const SessionFile& file : files) {
        total += file.size;
    }
    for (const SessionFile& file : files) {
        if (total <= budget) {
            break;
        }
        if (file.path == path_) {
            continue;
        }
        if (::unlink(file.path.c_str()) == 0) {
            total -= std::min(total, file.size);
        }
    }
}

void ObsRecorder::stop() noexcept
{
    if (running_) {
        {
            std::lock_guard<std::mutex> lock(mutex_);
            running_ = false;
        }
        wake_.notify_all();
    }
    if (writer_.joinable()) {
        writer_.join();
    }
    if (fd_ >= 0) {
        writeFooter();
        ::close(fd_);
        fd_ = -1;
    }
    if (started_ && config_.max_storage_gb > 0.0) {
        pruneOldestSessions();
    }
    started_ = false;
}

ObsRecorder::Stats ObsRecorder::stats() const
{
    Stats snapshot;
    snapshot.written = written_.load();
    snapshot.write_failures = write_failures_.load();
    snapshot.bytes_written = bytes_written_.load();
    snapshot.integrity_rejected = integrity_rejected_.load();
    std::lock_guard<std::mutex> lock(mutex_);
    snapshot.dropped = dropped_;
    snapshot.enqueue_ns_max = enqueue_ns_max_;
    snapshot.queue_high_water = queue_high_water_;
    snapshot.queue_depth = ring_size_;
    return snapshot;
}

std::vector<std::string> ObsRecorder::files() const
{
    std::lock_guard<std::mutex> lock(mutex_);
    return files_;
}

}  // namespace quadruped_deploy

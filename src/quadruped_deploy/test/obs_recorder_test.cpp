#include <gtest/gtest.h>

#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <iterator>
#include <string>
#include <vector>

#include <unistd.h>

#include "quadruped_deploy/obs_recorder.h"

namespace
{

using quadruped_deploy::ObsRecord;
using quadruped_deploy::ObsRecorder;
using quadruped_deploy::kObsRecordBytes;

// 在 /tmp 下创建唯一目录，并在作用域结束时删除。
class TempDir
{
public:
    TempDir()
    {
        char pattern[] = "/tmp/obs_recorder_test_XXXXXX";
        char* created = ::mkdtemp(pattern);
        if (created != nullptr) {
            path_ = created;
        }
    }

    ~TempDir()
    {
        if (!path_.empty()) {
            const std::string command = "rm -rf '" + path_ + "'";
            EXPECT_EQ(std::system(command.c_str()), 0)
                << "failed to remove " << path_;
        }
    }

    TempDir(const TempDir&) = delete;
    TempDir& operator=(const TempDir&) = delete;

    const std::string& path() const { return path_; }

private:
    std::string path_;
};

ObsRecorder::Config configFor(const std::string& save_path)
{
    ObsRecorder::Config config;
    config.enabled = true;
    config.save_path = save_path;
    config.max_storage_gb = 0.5;
    config.flush_interval_seconds = 0.001;
    config.batch_size = 8U;
    config.queue_capacity = 1024U;
    return config;
}

ObsRecorder::Provenance provenanceFor(const std::string& policy_name = "testpol")
{
    ObsRecorder::Provenance provenance;
    provenance.policy_name = policy_name;
    provenance.model_path = "/models/policy.rknn";
    provenance.model_sha256 = "deadbeef";
    provenance.config_path = "/models/config.yaml";
    provenance.metadata_path = "/models/metadata.yaml";
    provenance.history_length = 6U;
    provenance.single_observation_size = 47U;
    provenance.action_size = 12U;
    provenance.history_order = "frame_major_current_first";
    provenance.action_scale.assign(12U, 0.25F);
    provenance.default_joint_position.assign(12U, -0.5F);
    return provenance;
}

ObsRecord sampleRecord(std::uint64_t generation, double seed)
{
    ObsRecord record;
    record.generation = generation;
    record.fsm_state = 7U;
    record.policy_time = seed;
    record.monotonic_time = seed + 100.0;
    record.inference_ms = seed * 0.5;
    for (std::size_t i = 0U; i < record.policy_input.size(); ++i) {
        record.policy_input[i] = static_cast<float>(seed) + static_cast<float>(i);
    }
    for (std::size_t i = 0U; i < record.raw_action.size(); ++i) {
        record.raw_action[i] = static_cast<float>(seed) * 2.0F;
        record.limited_action[i] = static_cast<float>(seed) * 3.0F;
        record.joint_target[i] = static_cast<float>(seed) * 4.0F;
    }
    return record;
}

std::string readFile(const std::string& path)
{
    std::ifstream stream(path, std::ios::binary);
    return std::string((std::istreambuf_iterator<char>(stream)),
                       std::istreambuf_iterator<char>());
}

std::uint32_t readU32(const std::string& blob, std::size_t offset)
{
    std::uint32_t value = 0U;
    if (offset + sizeof(value) <= blob.size()) {
        std::memcpy(&value, blob.data() + offset, sizeof(value));
    }
    return value;
}

std::uint64_t readU64(const std::string& blob, std::size_t offset)
{
    std::uint64_t value = 0U;
    if (offset + sizeof(value) <= blob.size()) {
        std::memcpy(&value, blob.data() + offset, sizeof(value));
    }
    return value;
}

float readF32(const std::string& blob, std::size_t offset)
{
    float value = 0.0F;
    if (offset + sizeof(value) <= blob.size()) {
        std::memcpy(&value, blob.data() + offset, sizeof(value));
    }
    return value;
}

// 按 Python 读取器相同方式解析磁盘布局，使格式变化触发测试失败，而不是悄悄破坏运行记录。
struct ParsedLog
{
    std::string header;
    std::string footer;
    std::size_t record_count{0U};
    std::uint64_t first_index{0U};
    std::uint64_t last_index{0U};
    std::uint64_t last_generation{0U};
    float last_policy_input_tail{0.0F};
};

ParsedLog parseLog(const std::string& blob)
{
    ParsedLog parsed;
    if (blob.size() < 12U || blob.compare(0U, 8U, "S2ROBS01") != 0) {
        return parsed;
    }
    const std::uint32_t header_length = readU32(blob, 8U);
    const std::size_t records_offset = 12U + header_length;
    if (records_offset > blob.size()) {
        return parsed;
    }
    parsed.header = blob.substr(12U, header_length);

    std::size_t body_end = blob.size();
    if (blob.size() >= records_offset + 4U) {
        const std::uint32_t footer_length =
            readU32(blob, blob.size() - sizeof(std::uint32_t));
        if (footer_length > 0U && footer_length <= 65536U &&
            blob.size() >= records_offset + 4U + footer_length) {
            parsed.footer = blob.substr(blob.size() - 4U - footer_length,
                                        footer_length);
            body_end = blob.size() - 4U - footer_length;
        }
    }

    parsed.record_count = (body_end - records_offset) / kObsRecordBytes;
    if (parsed.record_count > 0U) {
        parsed.first_index = readU64(blob, records_offset);
        const std::size_t last = records_offset +
                                 (parsed.record_count - 1U) * kObsRecordBytes;
        parsed.last_index = readU64(blob, last);
        parsed.last_generation = readU64(blob, last + sizeof(std::uint64_t));
        // policy_input 位于四个标量字段（32 字节）和一个 double 之后。
        const std::size_t input_offset =
            last + sizeof(std::uint64_t) * 2U + sizeof(std::uint32_t) * 2U +
            sizeof(double) * 3U;
        const std::size_t tail =
            input_offset + sizeof(float) * (quadruped_deploy::kObsInputSize - 1U);
        parsed.last_policy_input_tail = readF32(blob, tail);
    }
    return parsed;
}

TEST(ObsRecorderTest, DisabledConfigCreatesNoFile)
{
    TempDir dir;
    ObsRecorder recorder;
    ObsRecorder::Config config = configFor(dir.path());
    config.enabled = false;

    std::string error;
    ASSERT_TRUE(recorder.start(config, provenanceFor(), &error)) << error;
    EXPECT_FALSE(recorder.enabled());
    EXPECT_FALSE(recorder.started());
    EXPECT_TRUE(recorder.files().empty());

    // 禁用时调用记录操作必须无副作用。
    recorder.record(sampleRecord(1U, 1.0));
    recorder.stop();
    EXPECT_EQ(recorder.stats().written, 0U);
}

TEST(ObsRecorderTest, RejectsEmptySavePath)
{
    ObsRecorder recorder;
    ObsRecorder::Config config = configFor(std::string());
    std::string error;
    EXPECT_FALSE(recorder.start(config, provenanceFor(), &error));
    EXPECT_FALSE(error.empty());
}

TEST(ObsRecorderTest, WritesSelfDescribingHeaderAndAllRecords)
{
    TempDir dir;
    ObsRecorder recorder;
    std::string error;
    ASSERT_TRUE(recorder.start(configFor(dir.path()), provenanceFor(), &error))
        << error;
    ASSERT_TRUE(recorder.started());
    ASSERT_EQ(recorder.files().size(), 1U);
    EXPECT_NE(recorder.path().find(dir.path() + "/obs/testpol-"),
              std::string::npos);

    constexpr std::size_t kCount = 250U;
    for (std::size_t i = 0U; i < kCount; ++i) {
        recorder.record(sampleRecord(3U, static_cast<double>(i)));
    }
    recorder.stop();

    const ObsRecorder::Stats stats = recorder.stats();
    EXPECT_EQ(stats.written, kCount);
    EXPECT_EQ(stats.dropped, 0U);
    EXPECT_EQ(stats.write_failures, 0U);
    EXPECT_EQ(stats.queue_depth, 0U);
    EXPECT_LE(stats.queue_high_water, configFor(dir.path()).queue_capacity);

    const ParsedLog parsed = parseLog(readFile(recorder.path()));
    ASSERT_EQ(parsed.record_count, kCount);
    EXPECT_EQ(parsed.first_index, 0U);
    EXPECT_EQ(parsed.last_index, kCount - 1U);
    EXPECT_EQ(parsed.last_generation, 3U);
    // 最后一条记录的种子为 kCount-1，因此最后一个输入元素为种子加 281。
    EXPECT_FLOAT_EQ(parsed.last_policy_input_tail,
                    static_cast<float>(kCount - 1U) + 281.0F);

    // 必须嵌入来源信息，使日志可独立解释。
    EXPECT_NE(parsed.header.find("\"policy_name\":\"testpol\""),
              std::string::npos);
    EXPECT_NE(parsed.header.find("\"model_sha256\":\"deadbeef\""),
              std::string::npos);
    EXPECT_NE(parsed.header.find("\"history_length\":6"), std::string::npos);
    EXPECT_NE(parsed.header.find("\"input_size\":282"), std::string::npos);
    EXPECT_NE(parsed.header.find("\"record_bytes\":1320"), std::string::npos);
    EXPECT_NE(parsed.header.find("\"history_order\":\"frame_major_current_first\""),
              std::string::npos);

    EXPECT_NE(parsed.footer.find("\"records\":250"), std::string::npos);
    EXPECT_NE(parsed.footer.find("\"dropped\":0"), std::string::npos);
    EXPECT_NE(parsed.footer.find("\"io_failed\":false"), std::string::npos);
}

TEST(ObsRecorderTest, AssignsMonotonicRecordIndicesAcrossInterleavedFlushes)
{
    TempDir dir;
    ObsRecorder recorder;
    std::string error;
    ASSERT_TRUE(recorder.start(configFor(dir.path()), provenanceFor(), &error))
        << error;

    // 同时覆盖批量触发和定时刷新路径。
    for (std::size_t i = 0U; i < 97U; ++i) {
        recorder.record(sampleRecord(1U, static_cast<double>(i)));
        if (i % 10U == 0U) {
            ::usleep(2000);
        }
    }
    recorder.stop();

    const ParsedLog parsed = parseLog(readFile(recorder.path()));
    EXPECT_EQ(parsed.record_count, 97U);
    EXPECT_EQ(parsed.first_index, 0U);
    EXPECT_EQ(parsed.last_index, 96U);
}

TEST(ObsRecorderTest, CountsDropsInsteadOfBlockingWhenQueueIsFull)
{
    TempDir dir;
    ObsRecorder recorder;
    ObsRecorder::Config config = configFor(dir.path());
    // 调用者密集执行 record() 时，不应发生刷新。
    config.queue_capacity = 4U;
    config.batch_size = 64U;
    config.flush_interval_seconds = 30.0;

    std::string error;
    ASSERT_TRUE(recorder.start(config, provenanceFor(), &error)) << error;
    for (std::size_t i = 0U; i < 50U; ++i) {
        recorder.record(sampleRecord(1U, static_cast<double>(i)));
    }

    const ObsRecorder::Stats during = recorder.stats();
    EXPECT_GT(during.dropped, 0U);
    EXPECT_LE(during.queue_high_water, config.queue_capacity);
    // record() 耗时必须远低于 20 ms 策略周期。
    EXPECT_LT(during.enqueue_ns_max, 20000000U);

    recorder.stop();
    const ObsRecorder::Stats after = recorder.stats();
    EXPECT_EQ(after.written + after.dropped, 50U);
}

TEST(ObsRecorderTest, RollsToANewFileWhenTheSizeLimitIsReached)
{
    TempDir dir;
    ObsRecorder recorder;
    ObsRecorder::Config config = configFor(dir.path());
    // 每个文件约一条记录，几乎立即触发分卷。
    config.max_file_gb = 1.0e-6;

    std::string error;
    ASSERT_TRUE(recorder.start(config, provenanceFor(), &error)) << error;
    for (std::size_t i = 0U; i < 20U; ++i) {
        recorder.record(sampleRecord(2U, static_cast<double>(i)));
    }
    recorder.stop();

    const std::vector<std::string> files = recorder.files();
    ASSERT_GE(files.size(), 2U);
    EXPECT_NE(files.front().find("testpol-"), std::string::npos);
    EXPECT_EQ(files.front().find(".part"), std::string::npos);
    EXPECT_NE(files.back().find(".part"), std::string::npos);

    // 每个分卷保留自己的文件头，总记录数保持不变。
    std::size_t total = 0U;
    for (const std::string& path : files) {
        const ParsedLog parsed = parseLog(readFile(path));
        EXPECT_NE(parsed.header.find("\"policy_name\":\"testpol\""),
                  std::string::npos);
        EXPECT_NE(parsed.footer.find("\"io_failed\":false"), std::string::npos);
        total += parsed.record_count;
    }
    EXPECT_EQ(total, 20U);
    EXPECT_EQ(recorder.stats().dropped, 0U);
}

TEST(ObsRecorderTest, RewritingASessionKeepsOnlyTheNewestFiles)
{
    TempDir dir;
    ObsRecorder::Config config = configFor(dir.path());
    config.max_storage_gb = 1.0e-7;  // 约 107 字节，强制触发旧日志清理。

    {
        ObsRecorder first;
        std::string error;
        ASSERT_TRUE(first.start(config, provenanceFor("first"), &error)) << error;
        first.record(sampleRecord(1U, 1.0));
        first.stop();
    }

    ObsRecorder second;
    std::string error;
    ASSERT_TRUE(second.start(config, provenanceFor("second"), &error)) << error;
    second.record(sampleRecord(1U, 2.0));
    second.stop();

    // 新会话保留；容量预算足够小，使旧会话被清理，避免无限累积。
    const ParsedLog parsed = parseLog(readFile(second.path()));
    EXPECT_NE(parsed.header.find("\"policy_name\":\"second\""),
              std::string::npos);
}

TEST(ObsRecorderTest, AcceptsOnlyStrictlyIncreasingRecordIndices)
{
    bool have_last = false;
    std::uint64_t last = 0U;

    // 第一条记录始终接受，包括索引零。
    EXPECT_TRUE(ObsRecorder::acceptRecordIndex(have_last, last, 0U));
    EXPECT_TRUE(ObsRecorder::acceptRecordIndex(have_last, last, 1U));
    EXPECT_TRUE(ObsRecorder::acceptRecordIndex(have_last, last, 2U));

    // 已取出并清空的槽位会再次出现零索引，必须拒绝；其他重复或倒退索引也必须拒绝。
    EXPECT_FALSE(ObsRecorder::acceptRecordIndex(have_last, last, 0U));
    EXPECT_FALSE(ObsRecorder::acceptRecordIndex(have_last, last, 2U));
    EXPECT_FALSE(ObsRecorder::acceptRecordIndex(have_last, last, 1U));
    // 被拒绝的记录不得改变门控状态。
    EXPECT_EQ(last, 2U);
    EXPECT_TRUE(ObsRecorder::acceptRecordIndex(have_last, last, 3U));

    // 缓冲区满导致丢弃记录所留下的序号空洞是合法的。
    EXPECT_TRUE(ObsRecorder::acceptRecordIndex(have_last, last, 900U));
    EXPECT_FALSE(ObsRecorder::acceptRecordIndex(have_last, last, 899U));
}

TEST(ObsRecorderTest, ReportsNoIntegrityRejectionsInNormalOperation)
{
    TempDir dir;
    ObsRecorder recorder;
    std::string error;
    ASSERT_TRUE(recorder.start(configFor(dir.path()), provenanceFor(), &error))
        << error;
    for (std::size_t i = 0U; i < 300U; ++i) {
        recorder.record(sampleRecord(1U, static_cast<double>(i)));
    }
    recorder.stop();

    const ParsedLog parsed = parseLog(readFile(recorder.path()));
    EXPECT_EQ(parsed.record_count, 300U);
    EXPECT_EQ(recorder.stats().integrity_rejected, 0U);
    EXPECT_EQ(recorder.stats().written, 300U);
}

}  // 命名空间结束。

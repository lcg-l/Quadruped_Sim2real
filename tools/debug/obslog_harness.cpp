// 验证工具：通过部署节点使用的同一路径驱动生产 ObsRecorder，并生成实际日志供 tools/debug/read_obs_log.py 解析；不属于常规构建。
// 在板端仓库根目录编译：
// g++ -std=c++17 -O2 -I src/quadruped_deploy/include -o /tmp/obslog_harness_bin tools/debug/obslog_harness.cpp src/quadruped_deploy/src/obs_recorder.cpp -lpthread
// 运行：/tmp/obslog_harness_bin /tmp/obslog_harness 200
// 然后读取：python3 tools/debug/read_obs_log.py /tmp/obslog_harness/obs/*.obslog

#include <cmath>
#include <cstdio>
#include <string>

#include "quadruped_deploy/obs_recorder.h"

int main(int argc, char** argv)
{
    const std::string save_path = argc > 1 ? argv[1] : "/tmp/obslog_harness";
    const std::size_t steps = argc > 2 ? static_cast<std::size_t>(std::stoul(argv[2]))
                                       : 200U;

    quadruped_deploy::ObsRecorder recorder;
    quadruped_deploy::ObsRecorder::Config config;
    config.enabled = true;
    config.save_path = save_path;
    config.max_storage_gb = 0.05;

    quadruped_deploy::ObsRecorder::Provenance provenance;
    provenance.policy_name = "trot_supermimic";
    provenance.model_path =
        "/home/hightorque/Quadruped_Sim2real/robot/ri_4530/policy/locomotion/trot/policy.rknn";
    provenance.model_sha256 =
        "36d52b092348db075030eb3a3610149fb39e11344477f9dfb509ee9d38b2ab74";
    provenance.config_path =
        "/home/hightorque/Quadruped_Sim2real/robot/ri_4530/policy/locomotion/trot/config.yaml";
    provenance.metadata_path =
        "/home/hightorque/Quadruped_Sim2real/robot/ri_4530/policy/locomotion/trot/metadata.yaml";
    provenance.history_length = 6U;
    provenance.single_observation_size = 47U;
    provenance.action_size = 12U;
    provenance.history_order = "frame_major_oldest_first";
    provenance.action_scale.assign(12U, 0.25F);
    provenance.default_joint_position.assign(12U, 0.0F);

    std::string error;
    if (!recorder.start(config, provenance, &error)) {
        std::fprintf(stderr, "start failed: %s\n", error.c_str());
        return 1;
    }

    // 模拟 50 Hz 的 RL 循环；记录中的 FSM 状态值设为 3。
    for (std::size_t step = 0U; step < steps; ++step) {
        quadruped_deploy::ObsRecord record;
        record.generation = 1U;
        record.fsm_state = 3U;
        record.policy_time = static_cast<double>(step) * 0.02;
        record.monotonic_time = 1000.0 + static_cast<double>(step) * 0.02;
        record.inference_ms = 1.5 + 0.25 * std::sin(static_cast<double>(step));
        for (std::size_t i = 0U; i < record.policy_input.size(); ++i) {
            record.policy_input[i] =
                static_cast<float>(i) * 0.01F + static_cast<float>(step) * 0.001F;
        }
        for (std::size_t i = 0U; i < record.raw_action.size(); ++i) {
            record.raw_action[i] = 0.8F;
            // 对几个关节限幅，使读取器的限幅检测器触发。
            record.limited_action[i] = (i < 2U) ? 0.3F : 0.8F;
            record.joint_target[i] = 0.5F * record.limited_action[i];
        }
        recorder.record(record);
    }

    recorder.stop();
    const quadruped_deploy::ObsRecorder::Stats stats = recorder.stats();
    std::printf("path=%s\n", recorder.path().c_str());
    std::printf("written=%llu dropped=%llu errors=%llu depth=%zu max_enqueue_us=%.3f\n",
                static_cast<unsigned long long>(stats.written),
                static_cast<unsigned long long>(stats.dropped),
                static_cast<unsigned long long>(stats.write_failures),
                stats.queue_depth,
                static_cast<double>(stats.enqueue_ns_max) / 1000.0);
    return 0;
}

// Verification harness: drives the production ObsRecorder through the same
// code path the deploy node uses, then leaves a real log file behind for the
// Python reader (tools/read_obs_log.py) to parse.  Not part of the build.
//
// Build on the board (single line, from the repository root):
//   g++ -std=c++17 -O2 -I src/quadruped_deploy/include -o /tmp/obslog_harness_bin /tmp/obslog_harness.cpp src/quadruped_deploy/src/obs_recorder.cpp -lpthread
// Run:  /tmp/obslog_harness_bin /tmp/obslog_harness 200
// Then: python3 tools/read_obs_log.py /tmp/obslog_harness/obs/*.obslog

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
    provenance.policy_name = "himloco";
    provenance.model_path =
        "/home/hightorque/Sim2real_master/policy/himloco/policy.rknn";
    provenance.model_sha256 =
        "36d52b092348db075030eb3a3610149fb39e11344477f9dfb509ee9d38b2ab74";
    provenance.config_path =
        "/home/hightorque/Sim2real_master/policy/himloco/config.yaml";
    provenance.metadata_path =
        "/home/hightorque/Sim2real_master/policy/himloco/metadata.yaml";
    provenance.history_length = 6U;
    provenance.single_observation_size = 47U;
    provenance.action_size = 12U;
    provenance.history_order = "frame_major_current_first";
    provenance.action_scale.assign(12U, 0.25F);
    provenance.default_joint_position.assign(12U, 0.0F);

    std::string error;
    if (!recorder.start(config, provenance, &error)) {
        std::fprintf(stderr, "start failed: %s\n", error.c_str());
        return 1;
    }

    // Emulate a 50 Hz RL loop at FSM state 3 (RUN).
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
            // Clamp a couple of joints so the reader's clamp detector fires.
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

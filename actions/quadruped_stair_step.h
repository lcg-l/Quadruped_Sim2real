#pragma once

#include "action_sequence.h"

#include <array>
#include <cmath>
#include <cstddef>
#include <string>
#include <utility>
#include <vector>

namespace actions {

struct QuadrupedStairStepConfig {
    bool enabled{true};

    // hip 目标使用 URDF 绝对角度：左腿为正，右腿为负；π/2 为 90°。
    double hip_abduction{1.57079632679};
    // 摆动一侧抬腿前，同一对中的另一条腿向机身内侧收拢形成三点支撑。
    double support_hip_adduction{0.30};

    // calf 收起后，在 hip 外展和 thigh 前送期间保持不动。
    double calf_tuck{-2.60};
    double front_thigh_forward{-0.20};
    double rear_thigh_forward{0.25};
    // Y 的后腿在 hip 外展前先向后摆，给台阶立面留出避障空间。
    double rear_thigh_backward{1.40};
    // Y 先让前腿趴低并保持不动，随后两条后腿同步绕上台阶。
    double rear_crouch_front_thigh{1.40};
    double rear_crouch_front_calf{-2.68};
    double rear_crouch_front_hip_abduction{0.30};
    // 前腿到达趴低姿态后允许失能，四腿站起阶段再恢复承重增益。
    double rear_front_prone_kp_scale{0.0};
    double rear_front_prone_kd_scale{0.0};

    double brace_duration_s{0.25};
    double support_adduct_duration_s{0.30};
    double calf_tuck_duration_s{0.35};
    double hip_abduct_duration_s{0.50};
    double thigh_forward_duration_s{0.70};
    double thigh_hold_duration_s{0.30};
    double hip_recover_duration_s{0.35};
    double support_hip_recover_duration_s{0.35};
    double calf_recover_duration_s{1.50};
    // 后腿完成前送后，hip 从外展 90°收回并越过零位轻微内收；
    // calf/thigh 保持收腿状态，直到两条后腿都完成后四腿一起站起。
    double rear_hip_adduction{0.30};
    double rear_thigh_backward_duration_s{0.50};
    double rear_hip_adduct_duration_s{1.00};
    double rear_front_crouch_abduct_duration_s{0.80};
    double rear_all_legs_stand_duration_s{1.80};
    // X 的右前腿使用独立加速倍率；Y 的两条后腿保持完全同步。
    double right_leg_motion_duration_scale{0.65};

    // 摆动腿与承重腿使用独立增益。
    double swing_kp_scale{1.10};
    double swing_kd_scale{1.15};
    double support_kp_scale{1.65};
    double support_kd_scale{1.50};
    double max_kp{45.0};
    double max_kd{3.50};

    // 允许持有完整摇杆指令触发；X/Y 均由动作组抢占策略输出。
    double max_start_command{1.00};
    double max_start_joint_velocity{1.50};
    // 允许从前腿已上台阶的非默认关节姿态继续触发 Y 或下一次 X。
    double max_start_pose_error{1.30};
    // 楼梯会产生较大纵向俯仰，但仍限制危险的侧向横滚。
    double max_start_pitch{0.75};
    double max_start_roll{0.35};
    double max_start_angular_velocity{0.60};
    double max_imu_age{0.10};
};

enum class StairStepStage {
    IDLE,
    FRONT_RUNNING,
    FRONT_COMPLETE,
    REAR_RUNNING,
    REAR_COMPLETE,
};

struct StairStepSample {
    SequenceStatus status{SequenceStatus::IDLE};
    StairStepStage stage{StairStepStage::IDLE};
    std::vector<double> target;
    std::vector<double> kp_scale;
    std::vector<double> kd_scale;
    std::size_t phase{0};
    std::string phase_name;
};

// X/Y 是两个完全独立的动作；每次完成后调用者恢复策略并将本对象 reset 到 IDLE。
// configure/startFront/startRear/sample/cancel 由调用者通过同一状态锁串行化。
class QuadrupedStairStep {
public:
    bool configure(const QuadrupedStairStepConfig& config,
                   const std::vector<double>& default_angles,
                   const std::vector<double>& joint_lower,
                   const std::vector<double>& joint_upper)
    {
        if (default_angles.size() != kDof ||
            joint_lower.size() != kDof || joint_upper.size() != kDof ||
            !valid(config) || !withinLimits(default_angles, joint_lower, joint_upper)) {
            return false;
        }

        config_ = config;
        default_angles_ = default_angles;
        joint_lower_ = joint_lower;
        joint_upper_ = joint_upper;

        // 初始化时也用标准站姿构造一次，尽早拒绝越过关节限位的参数。
        std::vector<double> ignored_final_pose;
        if (!keyframesWithinLimits(makeLegPairKeyframes(
                default_angles_, true, ignored_final_pose))) return false;
        if (!keyframesWithinLimits(makeLegPairKeyframes(
                default_angles_, false, ignored_final_pose))) return false;

        stage_ = StairStepStage::IDLE;
        return true;
    }

    bool startFront(const std::vector<double>& current_angles, double now_s)
    {
        if (!config_.enabled || stage_ != StairStepStage::IDLE ||
            !withinLimits(current_angles, joint_lower_, joint_upper_)) {
            return false;
        }

        auto keyframes = makeLegPairKeyframes(current_angles, true, front_final_pose_);
        if (!keyframesWithinLimits(keyframes) ||
            !front_sequence_.configure(kDof, std::move(keyframes)) ||
            !front_sequence_.start(current_angles, now_s)) {
            return false;
        }
        stage_ = StairStepStage::FRONT_RUNNING;
        return true;
    }

    bool startRear(const std::vector<double>& current_angles, double now_s)
    {
        if (!config_.enabled || stage_ != StairStepStage::IDLE ||
            !withinLimits(current_angles, joint_lower_, joint_upper_)) {
            return false;
        }

        auto keyframes = makeLegPairKeyframes(current_angles, false, rear_final_pose_);
        if (!keyframesWithinLimits(keyframes) ||
            !rear_sequence_.configure(kDof, std::move(keyframes)) ||
            !rear_sequence_.start(current_angles, now_s)) {
            return false;
        }
        stage_ = StairStepStage::REAR_RUNNING;
        return true;
    }

    StairStepSample sample(double now_s)
    {
        if (stage_ == StairStepStage::FRONT_RUNNING) {
            const auto sequence_sample = front_sequence_.sample(now_s);
            auto sample = decorate(sequence_sample, stage_, swingLeg(sequence_sample.phase, true));
            if (sequence_sample.status == SequenceStatus::FINISHED) {
                stage_ = StairStepStage::FRONT_COMPLETE;
                sample.stage = stage_;
                applySupportGains(sample);
            }
            return sample;
        }

        if (stage_ == StairStepStage::FRONT_COMPLETE) {
            return makeHoldSample(stage_, front_final_pose_, "front_complete");
        }

        if (stage_ == StairStepStage::REAR_RUNNING) {
            const auto sequence_sample = rear_sequence_.sample(now_s);
            auto sample = decorate(sequence_sample, stage_, kNoSwingLeg);
            applyRearPairSwingGains(sample, sequence_sample.phase);
            if (sequence_sample.status == SequenceStatus::FINISHED) {
                stage_ = StairStepStage::REAR_COMPLETE;
                sample.stage = stage_;
                applySupportGains(sample);
            }
            return sample;
        }

        if (stage_ == StairStepStage::REAR_COMPLETE) {
            return makeHoldSample(stage_, rear_final_pose_, "rear_complete");
        }
        return {};
    }

    void cancel()
    {
        front_sequence_.cancel();
        rear_sequence_.cancel();
        front_final_pose_.clear();
        rear_final_pose_.clear();
        stage_ = StairStepStage::IDLE;
    }

    bool frontComplete() const { return stage_ == StairStepStage::FRONT_COMPLETE; }
    bool rearComplete() const { return stage_ == StairStepStage::REAR_COMPLETE; }
    StairStepStage stage() const { return stage_; }
    double frontDuration() const { return pairDuration(true); }
    double rearDuration() const { return pairDuration(false); }

private:
    static constexpr std::size_t kDof = 12;
    static constexpr std::size_t kFrontLeft = 0;
    static constexpr std::size_t kFrontRight = 1;
    static constexpr std::size_t kRearLeft = 2;
    static constexpr std::size_t kRearRight = 3;
    static constexpr std::size_t kNoSwingLeg = 4;

    static bool positiveFinite(double value)
    {
        return std::isfinite(value) && value > 0.0;
    }

    static bool nonNegativeFinite(double value)
    {
        return std::isfinite(value) && value >= 0.0;
    }

    static bool valid(const QuadrupedStairStepConfig& config)
    {
        const std::array<double, 6> joint_targets = {
            config.calf_tuck,
            config.front_thigh_forward,
            config.rear_thigh_forward,
            config.rear_thigh_backward,
            config.rear_crouch_front_thigh,
            config.rear_crouch_front_calf
        };
        for (double value : joint_targets) {
            if (!std::isfinite(value)) return false;
        }

        return positiveFinite(config.hip_abduction) &&
               positiveFinite(config.support_hip_adduction) &&
               positiveFinite(config.brace_duration_s) &&
               positiveFinite(config.support_adduct_duration_s) &&
               positiveFinite(config.calf_tuck_duration_s) &&
               positiveFinite(config.hip_abduct_duration_s) &&
               positiveFinite(config.thigh_forward_duration_s) &&
               positiveFinite(config.thigh_hold_duration_s) &&
               positiveFinite(config.hip_recover_duration_s) &&
               positiveFinite(config.support_hip_recover_duration_s) &&
               positiveFinite(config.calf_recover_duration_s) &&
               config.rear_thigh_backward > config.rear_thigh_forward &&
               positiveFinite(config.rear_crouch_front_hip_abduction) &&
               config.rear_crouch_front_hip_abduction < config.hip_abduction &&
               nonNegativeFinite(config.rear_front_prone_kp_scale) &&
               nonNegativeFinite(config.rear_front_prone_kd_scale) &&
               positiveFinite(config.rear_hip_adduction) &&
               config.rear_hip_adduction < config.hip_abduction &&
               positiveFinite(config.rear_thigh_backward_duration_s) &&
               positiveFinite(config.rear_hip_adduct_duration_s) &&
               positiveFinite(config.rear_front_crouch_abduct_duration_s) &&
               positiveFinite(config.rear_all_legs_stand_duration_s) &&
               positiveFinite(config.right_leg_motion_duration_scale) &&
               positiveFinite(config.swing_kp_scale) &&
               positiveFinite(config.swing_kd_scale) &&
               positiveFinite(config.support_kp_scale) &&
               positiveFinite(config.support_kd_scale) &&
               positiveFinite(config.max_kp) &&
               positiveFinite(config.max_kd) &&
               positiveFinite(config.max_start_command) &&
               positiveFinite(config.max_start_joint_velocity) &&
               positiveFinite(config.max_start_pose_error) &&
               positiveFinite(config.max_start_pitch) &&
               positiveFinite(config.max_start_roll) &&
               positiveFinite(config.max_start_angular_velocity) &&
               positiveFinite(config.max_imu_age);
    }

    static bool withinLimits(const std::vector<double>& pose,
                             const std::vector<double>& lower,
                             const std::vector<double>& upper)
    {
        if (pose.size() != kDof || lower.size() != kDof || upper.size() != kDof) {
            return false;
        }
        for (std::size_t i = 0; i < pose.size(); ++i) {
            if (!std::isfinite(pose[i]) || !std::isfinite(lower[i]) ||
                !std::isfinite(upper[i]) || lower[i] > upper[i] ||
                pose[i] < lower[i] || pose[i] > upper[i]) {
                return false;
            }
        }
        return true;
    }

    bool keyframesWithinLimits(const std::vector<ActionKeyframe>& keyframes) const
    {
        for (const auto& keyframe : keyframes) {
            if (!withinLimits(keyframe.target, joint_lower_, joint_upper_)) return false;
        }
        return true;
    }

    static ActionKeyframe makeKeyframe(const std::string& name,
                                       const std::vector<double>& target,
                                       double duration_s)
    {
        return {name, target, duration_s, 1.0, 1.0};
    }

    std::vector<ActionKeyframe> makeLegPairKeyframes(
        const std::vector<double>& base_pose,
        bool front,
        std::vector<double>& final_pose) const
    {
        const std::string prefix = front ? "front_" : "rear_";

        std::vector<ActionKeyframe> keyframes;
        auto pose = base_pose;
        keyframes.push_back(makeKeyframe(prefix + "brace", pose,
                                         config_.brace_duration_s));
        if (front) {
            appendFrontLegCycle(keyframes, pose, default_angles_,
                                kFrontLeft, kFrontRight, "left",
                                +config_.hip_abduction,
                                +config_.support_hip_adduction, 1.0);
            appendFrontLegCycle(keyframes, pose, default_angles_,
                                kFrontRight, kFrontLeft, "right",
                                -config_.hip_abduction,
                                -config_.support_hip_adduction,
                                config_.right_leg_motion_duration_scale);
            final_pose = pose;
            return keyframes;
        }

        pose[kFrontLeft * 3] = +config_.rear_crouch_front_hip_abduction;
        pose[kFrontRight * 3] = -config_.rear_crouch_front_hip_abduction;
        pose[kFrontLeft * 3 + 1] = config_.rear_crouch_front_thigh;
        pose[kFrontRight * 3 + 1] = config_.rear_crouch_front_thigh;
        pose[kFrontLeft * 3 + 2] = config_.rear_crouch_front_calf;
        pose[kFrontRight * 3 + 2] = config_.rear_crouch_front_calf;
        keyframes.push_back(makeKeyframe("rear_front_legs_crouch_and_abduct", pose,
            config_.rear_front_crouch_abduct_duration_s));

        appendRearLegPairCycle(keyframes, pose);

        // 两条后腿完成后，前腿从低趴姿态与后腿一起平滑恢复默认姿态。
        pose = default_angles_;
        keyframes.push_back(makeKeyframe("rear_all_legs_stand_together", pose,
                                         config_.rear_all_legs_stand_duration_s));
        final_pose = pose;
        return keyframes;
    }

    void appendFrontLegCycle(std::vector<ActionKeyframe>& keyframes,
                             std::vector<double>& pose,
                             const std::vector<double>& recovery_pose,
                             std::size_t swing_leg,
                             std::size_t support_leg,
                             const char* side,
                             double swing_hip_target,
                             double support_hip_target,
                             double motion_duration_scale) const
    {
        const std::size_t hip = swing_leg * 3;
        const std::size_t thigh = hip + 1;
        const std::size_t calf = hip + 2;
        const std::size_t support_hip = support_leg * 3;
        const std::string leg_name = std::string("front_") + side;

        pose[support_hip] = support_hip_target;
        keyframes.push_back(makeKeyframe(leg_name + "_opposite_hip_adduct", pose,
                                         config_.support_adduct_duration_s *
                                             motion_duration_scale));

        pose[calf] = config_.calf_tuck;
        keyframes.push_back(makeKeyframe(leg_name + "_calf_tuck", pose,
                                         config_.calf_tuck_duration_s *
                                             motion_duration_scale));

        pose[hip] = swing_hip_target;
        keyframes.push_back(makeKeyframe(leg_name + "_hip_abduct", pose,
                                         config_.hip_abduct_duration_s *
                                             motion_duration_scale));

        pose[thigh] = config_.front_thigh_forward;
        keyframes.push_back(makeKeyframe(leg_name + "_thigh_forward", pose,
                                         config_.thigh_forward_duration_s *
                                             motion_duration_scale));

        // thigh 前送期间 calf 始终锁在收腿角度，避免小腿提前顶住台阶。
        keyframes.push_back(makeKeyframe(leg_name + "_thigh_hold_calf_locked", pose,
                                         config_.thigh_hold_duration_s *
                                             motion_duration_scale));

        // 前腿沿用已验证顺序：两个 hip 回正后，calf 再慢速展开。
        pose[hip] = recovery_pose[hip];
        keyframes.push_back(makeKeyframe(leg_name + "_swing_hip_recover", pose,
                                         config_.hip_recover_duration_s *
                                             motion_duration_scale));

        pose[support_hip] = recovery_pose[support_hip];
        keyframes.push_back(makeKeyframe(leg_name + "_support_hip_recover", pose,
                                         config_.support_hip_recover_duration_s *
                                             motion_duration_scale));

        pose[calf] = recovery_pose[calf];
        keyframes.push_back(makeKeyframe(leg_name + "_calf_slow_recover", pose,
                                         config_.calf_recover_duration_s));
    }

    void appendRearLegPairCycle(std::vector<ActionKeyframe>& keyframes,
                                std::vector<double>& pose) const
    {
        const std::size_t left_hip = kRearLeft * 3;
        const std::size_t right_hip = kRearRight * 3;

        // hip 外展前先将两条大腿向后摆，同时收起 calf，避免脚端横扫台阶立面。
        pose[left_hip + 1] = config_.rear_thigh_backward;
        pose[right_hip + 1] = config_.rear_thigh_backward;
        pose[left_hip + 2] = config_.calf_tuck;
        pose[right_hip + 2] = config_.calf_tuck;
        keyframes.push_back(makeKeyframe("rear_pair_thighs_back_and_calves_tuck", pose,
                                         config_.rear_thigh_backward_duration_s));

        pose[left_hip] = +config_.hip_abduction;
        pose[right_hip] = -config_.hip_abduction;
        keyframes.push_back(makeKeyframe("rear_pair_hips_abduct_90", pose,
                                         config_.hip_abduct_duration_s));

        pose[left_hip + 1] = config_.rear_thigh_forward;
        pose[right_hip + 1] = config_.rear_thigh_forward;
        keyframes.push_back(makeKeyframe("rear_pair_thighs_send_calves", pose,
                                         config_.thigh_forward_duration_s));

        keyframes.push_back(makeKeyframe("rear_pair_thighs_hold_calves_locked", pose,
                                         config_.thigh_hold_duration_s));

        // 两个 hip 同步从 ±90°越过零位内收，calf/thigh 继续保持锁定。
        pose[left_hip] = -config_.rear_hip_adduction;
        pose[right_hip] = +config_.rear_hip_adduction;
        keyframes.push_back(makeKeyframe("rear_pair_hips_recover_to_adduction", pose,
                                         config_.rear_hip_adduct_duration_s));
    }

    static std::size_t swingLeg(std::size_t phase, bool front)
    {
        if (front) {
            if (phase >= 2 && phase <= 8) return kFrontLeft;
            if (phase >= 10 && phase <= 16) return kFrontRight;
            return kNoSwingLeg;
        }
        return kNoSwingLeg;
    }

    StairStepSample decorate(const SequenceSample& source,
                             StairStepStage stage,
                             std::size_t swing_leg) const
    {
        StairStepSample sample;
        sample.status = source.status;
        sample.stage = stage;
        sample.target = source.target;
        sample.phase = source.phase;
        sample.phase_name = source.phase_name;
        applySupportGains(sample);
        if (swing_leg < 4) {
            const std::size_t first_joint = swing_leg * 3;
            for (std::size_t joint = first_joint; joint < first_joint + 3; ++joint) {
                sample.kp_scale[joint] = config_.swing_kp_scale;
                sample.kd_scale[joint] = config_.swing_kd_scale;
            }
        }
        return sample;
    }

    StairStepSample makeHoldSample(StairStepStage stage,
                                   const std::vector<double>& target,
                                   const char* name) const
    {
        StairStepSample sample;
        sample.status = SequenceStatus::FINISHED;
        sample.stage = stage;
        sample.target = target;
        sample.phase_name = name;
        applySupportGains(sample);
        return sample;
    }

    void applySupportGains(StairStepSample& sample) const
    {
        sample.kp_scale.assign(kDof, config_.support_kp_scale);
        sample.kd_scale.assign(kDof, config_.support_kd_scale);
    }

    void applyRearPairSwingGains(StairStepSample& sample, std::size_t phase) const
    {
        if (phase < 2 || phase > 6 || sample.kp_scale.size() != kDof ||
            sample.kd_scale.size() != kDof) {
            return;
        }
        for (std::size_t joint = 0; joint < kRearLeft * 3; ++joint) {
            sample.kp_scale[joint] = config_.rear_front_prone_kp_scale;
            sample.kd_scale[joint] = config_.rear_front_prone_kd_scale;
        }
        for (std::size_t joint = kRearLeft * 3; joint < kDof; ++joint) {
            sample.kp_scale[joint] = config_.swing_kp_scale;
            sample.kd_scale[joint] = config_.swing_kd_scale;
        }
    }

    double pairDuration(bool front) const
    {
        const double approach_duration =
            config_.support_adduct_duration_s + config_.calf_tuck_duration_s +
            config_.hip_abduct_duration_s +
            config_.thigh_forward_duration_s + config_.thigh_hold_duration_s;
        if (front) {
            const double front_motion_duration = approach_duration +
                config_.hip_recover_duration_s +
                config_.support_hip_recover_duration_s;
            return config_.brace_duration_s +
                   front_motion_duration *
                       (1.0 + config_.right_leg_motion_duration_scale) +
                   2.0 * config_.calf_recover_duration_s;
        }

        const double rear_pair_motion_duration =
            config_.rear_thigh_backward_duration_s + config_.hip_abduct_duration_s +
            config_.thigh_forward_duration_s + config_.thigh_hold_duration_s +
            config_.rear_hip_adduct_duration_s;
        return config_.brace_duration_s +
               config_.rear_front_crouch_abduct_duration_s +
               rear_pair_motion_duration + config_.rear_all_legs_stand_duration_s;
    }

    QuadrupedStairStepConfig config_;
    std::vector<double> default_angles_;
    std::vector<double> joint_lower_;
    std::vector<double> joint_upper_;
    std::vector<double> front_final_pose_;
    std::vector<double> rear_final_pose_;
    ActionSequence front_sequence_;
    ActionSequence rear_sequence_;
    StairStepStage stage_{StairStepStage::IDLE};
};

}  // namespace actions

#pragma once

#include "action_sequence.h"

#include <array>
#include <cmath>
#include <cstddef>
#include <utility>
#include <vector>

namespace actions {

struct QuadrupedJumpConfig {
    bool enabled{true};

    double hip_abduction{0.03};

    // 前腿压低、后腿稍伸长，使机身在蹬地前形成前倾。
    double front_crouch_thigh{2.35};
    double front_crouch_calf{-2.62};
    double rear_crouch_thigh{1.75};
    double rear_crouch_calf{-2.35};

    // 蹬地角度 – 支持前后腿独立（实现向前跳跃）
    // 前腿：大腿稍前伸，维持前半身高度
    double front_extend_thigh{0.30};
    double front_extend_calf{-1.05};
    // 后腿：大腿向后摆，小腿接近伸直，产生向前向上的冲量
    double rear_extend_thigh{-1.15};
    double rear_extend_calf{-1.15};

    // 空中收腿角度 – 对称
    double tuck_thigh{1.25};
    double tuck_calf{-2.20};

    // 落地缓冲角度 – 对称
    double landing_thigh{2.00};
    double landing_calf{-2.60};

    // 各阶段持续时间（秒）
    double preload_duration_s{0.50};
    double thrust_duration_s{0.24};
    double tuck_duration_s{0.15};
    double landing_duration_s{0.40};
    double recover_duration_s{0.50};
    double finish_settle_timeout_s{1.20};

    // 增益缩放
    double thrust_kp_scale{2.15};
    double flight_kp_scale{0.60};
    double landing_kd_scale{2.20};
    double max_kp{46.0};
    double max_kd{3.20};

    // 触发条件
    double max_start_command{0.08};
    double max_start_joint_velocity{1.2};
    double max_start_pose_error{0.50};
    double max_start_tilt{0.40};
    double max_start_angular_velocity{0.80};
    double max_imu_age{0.10};
};

class QuadrupedJump {
public:
    bool configure(const QuadrupedJumpConfig& config,
                   const std::vector<double>& default_angles,
                   const std::vector<double>& joint_lower,
                   const std::vector<double>& joint_upper)
    {
        if (default_angles.size() != kDof ||
            joint_lower.size() != kDof || joint_upper.size() != kDof ||
            !valid(config)) {
            return false;
        }

        config_ = config;
        default_angles_ = default_angles;

        // 构造各阶段姿态
        const auto crouch = makeForeAftPose(config.front_crouch_thigh,
                                            config.front_crouch_calf,
                                            config.rear_crouch_thigh,
                                            config.rear_crouch_calf);
        const auto extend = makeForeAftPose(config.front_extend_thigh,
                                            config.front_extend_calf,
                                            config.rear_extend_thigh,
                                            config.rear_extend_calf);
        const auto tuck = makePose(config.tuck_thigh, config.tuck_calf, true);
        const auto landing = makePose(config.landing_thigh, config.landing_calf, true);

        // 检查所有姿态是否在关节限位内
        if (!withinLimits(crouch, joint_lower, joint_upper) ||
            !withinLimits(extend, joint_lower, joint_upper) ||
            !withinLimits(tuck, joint_lower, joint_upper) ||
            !withinLimits(landing, joint_lower, joint_upper) ||
            !withinLimits(default_angles_, joint_lower, joint_upper)) {
            return false;
        }

        // 构建关键帧序列
        std::vector<ActionKeyframe> keyframes;
        keyframes.push_back({"preload", crouch, config.preload_duration_s, 1.0, 1.0});
        keyframes.push_back({"thrust", extend, config.thrust_duration_s,
                             config.thrust_kp_scale, 1.0});
        keyframes.push_back({"tuck", tuck, config.tuck_duration_s,
                             config.flight_kp_scale, 0.80});
        keyframes.push_back({"landing", landing, config.landing_duration_s,
                             1.0, config.landing_kd_scale});
        keyframes.push_back({"recover", default_angles_, config.recover_duration_s, 1.0, 1.0});
        return sequence_.configure(kDof, std::move(keyframes));
    }

    bool start(const std::vector<double>& current_angles, double now_s)
    {
        if (!config_.enabled) return false;
        return sequence_.start(current_angles, now_s);
    }

    SequenceSample sample(double now_s) { return sequence_.sample(now_s); }
    void cancel() { sequence_.cancel(); }
    bool isActive() const { return sequence_.isActive(); }
    double totalDuration() const { return sequence_.totalDuration(); }

private:
    static constexpr std::size_t kDof = 12;

    static bool positiveFinite(double value)
    {
        return std::isfinite(value) && value > 0.0;
    }

    static bool valid(const QuadrupedJumpConfig& config)
    {
        // 检查所有角度参数的有限性
        const std::array<double, 13> angles = {
            config.hip_abduction,
            config.front_crouch_thigh, config.front_crouch_calf,
            config.rear_crouch_thigh, config.rear_crouch_calf,
            config.front_extend_thigh, config.front_extend_calf,
            config.rear_extend_thigh, config.rear_extend_calf,
            config.tuck_thigh, config.tuck_calf,
            config.landing_thigh, config.landing_calf
        };
        for (double angle : angles) {
            if (!std::isfinite(angle)) return false;
        }

        return positiveFinite(config.preload_duration_s) &&
               positiveFinite(config.thrust_duration_s) &&
               positiveFinite(config.tuck_duration_s) &&
               positiveFinite(config.landing_duration_s) &&
               positiveFinite(config.recover_duration_s) &&
               positiveFinite(config.finish_settle_timeout_s) &&
               positiveFinite(config.thrust_kp_scale) &&
               positiveFinite(config.flight_kp_scale) &&
               positiveFinite(config.landing_kd_scale) &&
               positiveFinite(config.max_kp) &&
               positiveFinite(config.max_kd) &&
               positiveFinite(config.max_start_command) &&
               positiveFinite(config.max_start_joint_velocity) &&
               positiveFinite(config.max_start_pose_error) &&
               positiveFinite(config.max_start_tilt) &&
               positiveFinite(config.max_start_angular_velocity) &&
               positiveFinite(config.max_imu_age);
    }

    static bool withinLimits(const std::vector<double>& pose,
                             const std::vector<double>& lower,
                             const std::vector<double>& upper)
    {
        for (std::size_t i = 0; i < pose.size(); ++i) {
            if (!std::isfinite(pose[i]) || !std::isfinite(lower[i]) ||
                !std::isfinite(upper[i]) || lower[i] > upper[i] ||
                pose[i] < lower[i] || pose[i] > upper[i]) {
                return false;
            }
        }
        return true;
    }

    // 构造四腿对称姿态（用于蓄力、收腿、落地）
    std::vector<double> makePose(double thigh, double calf, bool abduct) const
    {
        std::vector<double> pose = default_angles_;
        for (std::size_t leg = 0; leg < 4; ++leg) {
            const std::size_t joint = leg * 3;
            if (abduct) pose[joint] += leg % 2 == 0 ? config_.hip_abduction : -config_.hip_abduction;
            pose[joint + 1] = thigh;
            pose[joint + 2] = calf;
        }
        return pose;
    }

    std::vector<double> makeForeAftPose(double front_thigh,
                                        double front_calf,
                                        double rear_thigh,
                                        double rear_calf) const
    {
        std::vector<double> pose = default_angles_;
        for (std::size_t leg = 0; leg < 4; ++leg) {
            const std::size_t j = leg * 3;
            pose[j] += leg % 2 == 0 ? config_.hip_abduction : -config_.hip_abduction;
            if (leg < 2) {
                pose[j + 1] = front_thigh;
                pose[j + 2] = front_calf;
            } else {
                pose[j + 1] = rear_thigh;
                pose[j + 2] = rear_calf;
            }
        }
        return pose;
    }

    QuadrupedJumpConfig config_;
    std::vector<double> default_angles_;
    ActionSequence sequence_;
};

}  // namespace actions

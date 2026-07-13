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

    double hip_abduction{0.05};
    double crouch_thigh{1.25};
    double crouch_calf{-2.35};
    double extend_thigh{0.55};
    double extend_calf{-1.05};
    double tuck_thigh{1.15};
    double tuck_calf{-2.15};
    double landing_thigh{1.25};
    double landing_calf{-2.35};

    double preload_duration_s{0.35};
    double thrust_duration_s{0.12};
    double tuck_duration_s{0.18};
    double landing_duration_s{0.30};
    double recover_duration_s{0.50};

    double thrust_kp_scale{1.25};
    double flight_kp_scale{0.75};
    double landing_kd_scale{1.60};
    double max_kp{30.0};
    double max_kd{2.0};
    double max_start_command{0.05};
    double max_start_joint_velocity{1.0};
    double max_start_pose_error{0.35};
    double max_start_tilt{0.25};
    double max_start_angular_velocity{0.50};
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

        const auto crouch = makePose(config.crouch_thigh, config.crouch_calf, true);
        const auto extend = makePose(config.extend_thigh, config.extend_calf, true);
        const auto tuck = makePose(config.tuck_thigh, config.tuck_calf, true);
        const auto landing = makePose(config.landing_thigh, config.landing_calf, true);
        if (!withinLimits(crouch, joint_lower, joint_upper) ||
            !withinLimits(extend, joint_lower, joint_upper) ||
            !withinLimits(tuck, joint_lower, joint_upper) ||
            !withinLimits(landing, joint_lower, joint_upper) ||
            !withinLimits(default_angles_, joint_lower, joint_upper)) {
            return false;
        }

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
        const std::array<double, 9> angles = {
            config.hip_abduction,
            config.crouch_thigh, config.crouch_calf,
            config.extend_thigh, config.extend_calf,
            config.tuck_thigh, config.tuck_calf,
            config.landing_thigh, config.landing_calf,
        };
        for (double angle : angles) {
            if (!std::isfinite(angle)) return false;
        }

        return positiveFinite(config.preload_duration_s) &&
               positiveFinite(config.thrust_duration_s) &&
               positiveFinite(config.tuck_duration_s) &&
               positiveFinite(config.landing_duration_s) &&
               positiveFinite(config.recover_duration_s) &&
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

    QuadrupedJumpConfig config_;
    std::vector<double> default_angles_;
    ActionSequence sequence_;
};

}  // namespace actions

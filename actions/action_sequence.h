#pragma once

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <string>
#include <utility>
#include <vector>

namespace actions {

struct ActionKeyframe {
    std::string name;
    std::vector<double> target;
    double duration_s{0.0};
    double kp_scale{1.0};
    double kd_scale{1.0};
};

enum class SequenceStatus {
    IDLE,
    RUNNING,
    FINISHED,
};

struct SequenceSample {
    SequenceStatus status{SequenceStatus::IDLE};
    std::vector<double> target;
    double kp_scale{1.0};
    double kd_scale{1.0};
    std::size_t phase{0};
    std::string phase_name;
};

// The caller serializes configure/start/sample/cancel calls.
class ActionSequence {
public:
    bool configure(std::size_t dof, std::vector<ActionKeyframe> keyframes)
    {
        if (dof == 0 || keyframes.empty()) return false;
        for (const auto& keyframe : keyframes) {
            if (keyframe.target.size() != dof ||
                !std::isfinite(keyframe.duration_s) || keyframe.duration_s <= 0.0 ||
                !std::isfinite(keyframe.kp_scale) || keyframe.kp_scale <= 0.0 ||
                !std::isfinite(keyframe.kd_scale) || keyframe.kd_scale <= 0.0) {
                return false;
            }
            for (double value : keyframe.target) {
                if (!std::isfinite(value)) return false;
            }
        }

        dof_ = dof;
        keyframes_ = std::move(keyframes);
        cancel();
        return true;
    }

    bool start(const std::vector<double>& start_target, double now_s)
    {
        if (keyframes_.empty() || start_target.size() != dof_ || !std::isfinite(now_s)) {
            return false;
        }
        for (double value : start_target) {
            if (!std::isfinite(value)) return false;
        }

        start_target_ = start_target;
        started_at_s_ = now_s;
        active_ = true;
        return true;
    }

    SequenceSample sample(double now_s)
    {
        SequenceSample sample;
        if (!active_ || !std::isfinite(now_s)) return sample;

        const double elapsed_s = std::max(0.0, now_s - started_at_s_);
        double phase_started_at_s = 0.0;
        std::size_t phase = 0;
        while (phase < keyframes_.size() &&
               elapsed_s >= phase_started_at_s + keyframes_[phase].duration_s) {
            phase_started_at_s += keyframes_[phase].duration_s;
            ++phase;
        }

        if (phase >= keyframes_.size()) {
            active_ = false;
            const auto& final_keyframe = keyframes_.back();
            sample.status = SequenceStatus::FINISHED;
            sample.target = final_keyframe.target;
            sample.kp_scale = final_keyframe.kp_scale;
            sample.kd_scale = final_keyframe.kd_scale;
            sample.phase = keyframes_.size() - 1;
            sample.phase_name = final_keyframe.name;
            return sample;
        }

        const auto& keyframe = keyframes_[phase];
        const auto& from = phase == 0 ? start_target_ : keyframes_[phase - 1].target;
        const double phase_elapsed_s = elapsed_s - phase_started_at_s;
        const double alpha = smoothStep(phase_elapsed_s / keyframe.duration_s);

        sample.status = SequenceStatus::RUNNING;
        sample.target.resize(dof_);
        for (std::size_t i = 0; i < dof_; ++i) {
            sample.target[i] = from[i] + (keyframe.target[i] - from[i]) * alpha;
        }
        sample.kp_scale = keyframe.kp_scale;
        sample.kd_scale = keyframe.kd_scale;
        sample.phase = phase;
        sample.phase_name = keyframe.name;
        return sample;
    }

    void cancel()
    {
        active_ = false;
        start_target_.clear();
        started_at_s_ = 0.0;
    }

    bool isActive() const { return active_; }

    double totalDuration() const
    {
        double duration_s = 0.0;
        for (const auto& keyframe : keyframes_) duration_s += keyframe.duration_s;
        return duration_s;
    }

private:
    static double smoothStep(double value)
    {
        const double t = std::max(0.0, std::min(value, 1.0));
        return t * t * (3.0 - 2.0 * t);
    }

    std::size_t dof_{0};
    std::vector<ActionKeyframe> keyframes_;
    std::vector<double> start_target_;
    double started_at_s_{0.0};
    bool active_{false};
};

}  // namespace actions

#include "quadruped_fsm/flip_trajectory.h"
#include <algorithm>
#include <cmath>
#include <fstream>
#include <sstream>
#include <stdexcept>
namespace quadruped_fsm {
const char* flipMotionName(FlipMotion motion) noexcept {
    switch (motion) {
    case FlipMotion::FRONT: return "front";
    case FlipMotion::LEFT: return "left";
    case FlipMotion::RIGHT: return "right";
    case FlipMotion::BACK: return "back";
    default: return "none";
    }
}
bool FlipTrajectory::load(const std::string& path, const JointArray& lower,
                           const JointArray& upper, double max_torque, std::string* error) {
    samples_.clear();
    const auto fail = [&](const std::string& why) { if (error) *error = path + ": " + why; return false; };
    if (!std::isfinite(max_torque) || max_torque <= 0 || max_torque > 9.5) return fail("invalid torque cap");
    std::ifstream file(path);
    if (!file) return fail("cannot open trajectory");
    std::vector<FlipSample> samples;
    std::string line;
    bool airborne = false, landed = false;
    while (std::getline(file, line)) {
        if (line.empty() || line[0] == '#') continue;
        std::replace(line.begin(), line.end(), ',', ' ');
        std::istringstream row(line);
        FlipSample s;
        if (!(row >> s.time >> s.stage >> s.kp >> s.kd >> s.torque_limit)) return fail("invalid row");
        for (auto& q : s.target) if (!(row >> q) || !std::isfinite(q)) return fail("invalid joint target");
        std::string extra;
        if (row >> extra) return fail("extra columns");
        if (!std::isfinite(s.time) || !std::isfinite(s.kp) || !std::isfinite(s.kd) ||
            !std::isfinite(s.torque_limit) || s.time < 0 || s.time > 12 ||
            s.stage < 0 || s.stage > 4 || s.kp <= 0 || s.kp > 80 || s.kd < 0 || s.kd > 3 ||
            s.torque_limit <= 0 || s.torque_limit > max_torque + 1e-6) return fail("sample outside limits");
        if (samples.empty() ? std::abs(s.time) > 1e-6 :
            std::abs(s.time - samples.back().time - 0.0025) > 1e-6) return fail("expected contiguous 400 Hz samples from zero");
        for (std::size_t j = 0; j < kNumJoints; ++j) {
            // 允许源目标超出硬关节范围：源 PD 限制力矩而非 q_des；实际反馈范围由后端限制。
            if (!std::isfinite(lower[j]) || !std::isfinite(upper[j]) || lower[j] >= upper[j] ||
                s.target[j] < lower[j] - 0.35 || s.target[j] > upper[j] + 0.35) return fail("reference exceeds joint envelope");
        }
        airborne |= s.stage == 3;
        landed |= airborne && s.stage == 4;
        samples.push_back(s);
    }
    if (samples.size() < 100 || !airborne || !landed || samples.back().stage != 4) return fail("incomplete flip");
    if (error) error->clear();
    samples_ = std::move(samples);
    return true;
}
const FlipSample& FlipTrajectory::sample(double time) const {
    if (samples_.empty() || !std::isfinite(time) || time < 0) throw std::invalid_argument("invalid flip sample request");
    auto it = std::upper_bound(samples_.begin(), samples_.end(), time + 1e-9,
        [](double t, const FlipSample& s) { return t < s.time; });
    return it == samples_.begin() ? samples_.front() : *std::prev(it);
}
double flipTorque(double requested, double velocity, double cap) noexcept {
    if (!std::isfinite(requested) || !std::isfinite(velocity) || !std::isfinite(cap) || cap <= 0 || cap > 9.5) return 0.0;
    double limit = cap;
    if (requested * velocity >= 0) {
        constexpr double a = 0.128416, b = 0.699618, c = 19.833274;
        const double d = std::max(0.0, b*b - 4*a*(std::abs(velocity)-c));
        const double motor_limit = std::abs(velocity) > 20.0 ? 0.0 :
            std::clamp((-b + std::sqrt(d))/(2*a), 0.0, 10.0);
        limit = std::min(limit, motor_limit);
    }
    return std::clamp(requested, -limit, limit);
}
}

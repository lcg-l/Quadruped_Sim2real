#ifndef QUADRUPED_FSM_FLIP_TRAJECTORY_H
#define QUADRUPED_FSM_FLIP_TRAJECTORY_H
#include "quadruped_fsm/fsm_types.h"
#include <string>
#include <vector>
namespace quadruped_fsm {
struct FlipSample {
    double time{0.0};
    int stage{0};
    double kp{0.0}, kd{0.0}, torque_limit{0.0};
    JointArray target{};
};
// 预加载且不可变的 400 Hz 关节指令，控制循环不访问文件系统。
class FlipTrajectory {
public:
    bool load(const std::string& path, const JointArray& lower,
              const JointArray& upper, double max_torque, std::string* error);
    const FlipSample& sample(double time) const;
    bool ready() const noexcept { return !samples_.empty(); }
    double duration() const noexcept { return samples_.empty() ? 0.0 : samples_.back().time; }
private:
    std::vector<FlipSample> samples_;
};
// 与 Stage_Wise QuadrupedMixin 相同的驱动和制动力矩包络。
double flipTorque(double requested, double velocity, double cap) noexcept;
const char* flipMotionName(FlipMotion motion) noexcept;
}
#endif

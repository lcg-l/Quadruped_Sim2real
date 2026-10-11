#ifndef QUADRUPED_FSM_POSE_INTERPOLATOR_H
#define QUADRUPED_FSM_POSE_INTERPOLATOR_H

#include "quadruped_fsm/fsm_types.h"

namespace quadruped_fsm
{

// 确定性的 12 关节平滑插值轨迹，不依赖自身时钟；调用者提供已运行时间，因此可安全用于实时循环。
class PoseInterpolator
{
public:
    PoseInterpolator() noexcept = default;

    // 启动轨迹。姿态或时长包含非有限值时返回 false，且保持原轨迹不变。零时长表示立即切换到目标姿态。
    bool start(const JointArray& from,
              const JointArray& to,
              double duration_sec) noexcept;

    JointArray sample(double elapsed_sec) const noexcept;
    bool finished(double elapsed_sec) const noexcept;
    bool active() const noexcept { return active_; }
    void cancel() noexcept { active_ = false; }

    const JointArray& from() const noexcept { return from_; }
    const JointArray& to() const noexcept { return to_; }
    double duration() const noexcept { return duration_sec_; }

private:
    static bool finitePose(const JointArray& pose) noexcept;

    JointArray from_{};
    JointArray to_{};
    double duration_sec_{0.0};
    bool active_{false};
};

}  // 命名空间结束：quadruped_fsm

#endif  // 头文件保护结束：QUADRUPED_FSM_POSE_INTERPOLATOR_H。

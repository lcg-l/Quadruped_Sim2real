#ifndef QUADRUPED_DEPLOY_OBSERVATION_SYNCHRONIZER_H_
#define QUADRUPED_DEPLOY_OBSERVATION_SYNCHRONIZER_H_

#include <array>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <mutex>
#include <string>

namespace quadruped_deploy
{

// 时间均为主机稳态时钟记录的接收时间，不是硬件采样时间。对齐现有测量，不预测未来状态。
class ObservationSynchronizer
{
public:
    static constexpr std::size_t kJointCount = 12U;
    using Joints = std::array<double, kJointCount>;
    using Sequences = std::array<std::uint64_t, kJointCount>;
    using Vec3 = std::array<double, 3U>;
    using Quaternion = std::array<double, 4U>;  // w, x, y, z.

    struct Frame
    {
        Joints position{};
        Joints velocity{};
        Vec3 angular_velocity{};
        Vec3 projected_gravity{};
        Quaternion orientation{{1.0, 0.0, 0.0, 0.0}};
        double time{0.0};
        // 保留原始插值上端点，用于诊断。
        Joints joint_received_at{};
        Sequences joint_sequence{};
        std::uint64_t topology_generation{0U};
        double imu_received_at{0.0};
        double oldest_source_time{0.0};
        double max_interpolation_span{0.0};
    };

    void pushJoints(const Joints& position, const Joints& velocity,
                    const Joints& received_at, const Sequences& sequence,
                    std::uint64_t topology_generation);
    void pushImu(double received_at, const Vec3& angular_velocity,
                 const Vec3& projected_gravity, const Quaternion& orientation);
    void pushImu(double received_at, const Vec3& angular_velocity,
                 const Vec3& projected_gravity);

    // 选择所有数据流均覆盖的最新时间。每路必须有精确样本或两个包围样本，绝不外推。after_time 防止缓存帧重复进入历史。失败时不修改输出；max_age 限制每个来源端点的年龄。
    bool sample(double now, double after_time, double max_age,
                Frame& output, std::string* error = nullptr) const;

private:
    struct JointSample
    {
        double time;
        double position;
        double velocity;
        std::uint64_t sequence;
    };
    struct ImuSample
    {
        double time;
        Vec3 angular_velocity;
        Vec3 projected_gravity;
        Quaternion orientation;
    };

    mutable std::mutex mutex_;
    std::array<std::deque<JointSample>, kJointCount> joints_;
    std::deque<ImuSample> imu_;
    std::uint64_t topology_generation_{0U};
    bool have_topology_{false};
};

}  // 命名空间结束：quadruped_deploy

#endif  // 头文件保护结束：QUADRUPED_DEPLOY_OBSERVATION_SYNCHRONIZER_H_。

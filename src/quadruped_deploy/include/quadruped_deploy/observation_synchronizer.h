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

// Times are host steady-clock receive times, not hardware sample times.
// This aligns the available measurements without predicting future state.
class ObservationSynchronizer
{
public:
    static constexpr std::size_t kJointCount = 12U;
    using Joints = std::array<double, kJointCount>;
    using Sequences = std::array<std::uint64_t, kJointCount>;
    using Vec3 = std::array<double, 3U>;

    struct Frame
    {
        Joints position{};
        Joints velocity{};
        Vec3 angular_velocity{};
        Vec3 projected_gravity{};
        double time{0.0};
        // Original upper interpolation endpoints, retained for diagnostics.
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
                 const Vec3& projected_gravity);

    // Select the latest time covered by every stream. Each stream must have
    // either an exact sample or two enclosing samples; never extrapolate.
    // after_time prevents a cached frame from becoming another history step.
    // Output is unchanged on failure. max_age bounds every source endpoint.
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
    };

    mutable std::mutex mutex_;
    std::array<std::deque<JointSample>, kJointCount> joints_;
    std::deque<ImuSample> imu_;
    std::uint64_t topology_generation_{0U};
    bool have_topology_{false};
};

}  // namespace quadruped_deploy

#endif  // QUADRUPED_DEPLOY_OBSERVATION_SYNCHRONIZER_H_

#ifndef QUADRUPED_DEPLOY_ROBOT_BACKEND_H_
#define QUADRUPED_DEPLOY_ROBOT_BACKEND_H_

#include <array>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include <livelybot_serial/hardware/robot.h>

namespace quadruped_deploy
{

constexpr std::size_t kMotorCount = 12U;
using JointArray = std::array<double, kMotorCount>;
using MotorFeedbackQueryResult = livelybot_serial::motor_query_result;

struct JointFeedbackInfo
{
    JointArray received_ros_seconds{};
    JointArray received_monotonic_seconds{};
    std::array<std::uint64_t, kMotorCount> receive_sequence{};
    std::uint64_t topology_generation{0U};
};

// A value-only startup diagnostic for one configured motor.  "connected"
// means that a state response was received recently; it does not imply that
// the motor is fault-free or that powered actuation is permitted.
struct MotorConnectionStatus
{
    std::size_t index{0U};
    int id{0};
    int canboard{0};
    int canport{0};
    std::string name;
    std::uint8_t mode{0U};
    std::uint8_t fault{0U};
    double feedback_age_seconds{-1.0};
    bool feedback_received{false};
    bool connected{false};
};

struct RobotBackendConfig
{
    std::array<int, kMotorCount> direction{};
    JointArray motor_zero_angles{};
    JointArray joint_lower{};
    JointArray joint_upper{};
    JointArray joint_damping{};
    JointArray joint_frictionloss{};
    std::array<bool, 256U> allowed_feedback_modes{};
    double max_kp{0.0};
    double max_kd{0.0};
    double max_target_position_error{0.0};
    double feedback_joint_limit_margin{0.0};
    bool feedback_mode_verified{false};
    bool reference_project_compatibility{false};
};

// The deployment node is the sole owner of this adapter and of the
// livelybot_serial::robot instance.  It deliberately exposes only the
// position/velocity feedback and target/stop operations needed by the
// controller; state-machine and policy code never reaches the SDK directly.
class RobotBackend
{
public:
    explicit RobotBackend(const RobotBackendConfig& config);
    ~RobotBackend() = default;

    RobotBackend(const RobotBackend&) = delete;
    RobotBackend& operator=(const RobotBackend&) = delete;

    bool initialize(std::string* error = nullptr);
    bool initialized() const noexcept { return robot_ != nullptr; }
    std::size_t motorCount() const noexcept;

    // Ask the transport for a fresh state response and return a per-motor
    // connection snapshot.  This is intentionally diagnostic-only: a false
    // result is reported by the caller and remains subject to the normal
    // safety monitor before any enable request can be accepted.
    bool readMotorConnectionStatus(double now_seconds,
                                   double freshness_timeout_seconds,
                                   std::vector<MotorConnectionStatus>& status,
                                   std::string* error = nullptr);

    // Poll the motor controllers for a fresh state frame.  The SDK stores
    // feedback in a cache; reading that cache alone does not cause another
    // frame to be requested.
    // "sent" only confirms transport writes, not receipt of new feedback.
    MotorFeedbackQueryResult requestMotorFeedback(std::string* error = nullptr);

    bool readJointState(JointArray& position,
                        JointArray& velocity,
                        std::string* error = nullptr,
                        JointFeedbackInfo* feedback_info = nullptr);

    bool sendTargets(const JointArray& target,
                     const JointArray& kp,
                     const JointArray& kd,
                     std::string* error = nullptr);

    // MODE_STOP is transmitted and the UART output queues are drained before
    // this returns.  This is the only emergency/disable path used by deploy.
    bool stopAndFlush(unsigned int repetitions = 3U);

    bool feedbackHealthy(double now_seconds,
                         double timeout_seconds,
                         double position_threshold,
                         double velocity_threshold,
                         std::string* error = nullptr);

private:
    static bool finiteArray(const JointArray& values) noexcept;

    RobotBackendConfig config_{};
    std::shared_ptr<livelybot_serial::robot> robot_;
};

}  // namespace quadruped_deploy

#endif  // QUADRUPED_DEPLOY_ROBOT_BACKEND_H_

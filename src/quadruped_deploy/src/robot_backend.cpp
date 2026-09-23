#include "quadruped_deploy/robot_backend.h"
#include "quadruped_deploy/motor_feedback_safety.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <exception>
#include <chrono>
#include <thread>
#include <vector>

namespace quadruped_deploy
{

namespace
{

using MotorSnapshot = livelybot_serial::motor_feedback_snapshot;
using MotorSnapshotArray = std::array<MotorSnapshot, kMotorCount>;

bool readMotorSnapshots(livelybot_serial::robot& robot,
                        MotorSnapshotArray& snapshots,
                        std::string* error)
{
    std::vector<MotorSnapshot> unordered_snapshots;
    if (!robot.get_motor_feedback_snapshots(unordered_snapshots) ||
        unordered_snapshots.size() != kMotorCount) {
        if (error != nullptr) {
            *error = "failed to obtain exactly 12 motor feedback snapshots";
        }
        return false;
    }

    std::array<bool, kMotorCount> seen{};
    for (const MotorSnapshot& snapshot : unordered_snapshots) {
        if (snapshot.index >= kMotorCount || seen[snapshot.index]) {
            if (error != nullptr) {
                *error = "invalid or duplicate motor feedback index " +
                         std::to_string(snapshot.index);
            }
            return false;
        }
        snapshots[snapshot.index] = snapshot;
        seen[snapshot.index] = true;
    }
    return true;
}

}  // namespace

RobotBackend::RobotBackend(const RobotBackendConfig& config)
    : config_(config)
{
}

bool RobotBackend::initialize(std::string* error)
{
    if (error != nullptr) {
        error->clear();
    }
    try {
        robot_ = std::make_shared<livelybot_serial::robot>();
    } catch (const std::exception& exception) {
        if (error != nullptr) {
            *error = std::string("failed to construct livelybot robot: ") +
                     exception.what();
        }
        robot_.reset();
        return false;
    } catch (...) {
        if (error != nullptr) {
            *error = "failed to construct livelybot robot";
        }
        robot_.reset();
        return false;
    }

    if (robot_ == nullptr || !robot_->is_initialized()) {
        if (error != nullptr) {
            *error = "livelybot robot topology is not initialized";
            if (robot_ != nullptr && !robot_->last_error().empty()) {
                *error += ": " + robot_->last_error();
            }
        }
        robot_.reset();
        return false;
    }

    MotorSnapshotArray snapshots{};
    if (!readMotorSnapshots(*robot_, snapshots, error)) {
        robot_.reset();
        return false;
    }
    return true;
}

std::size_t RobotBackend::motorCount() const noexcept
{
    return robot_ == nullptr ? 0U : robot_->motor_count();
}

bool RobotBackend::readMotorConnectionStatus(
    const double now_seconds, const double freshness_timeout_seconds,
    std::vector<MotorConnectionStatus>& status, std::string* error)
{
    status.clear();
    if (error != nullptr) {
        error->clear();
    }
    if (!initialized()) {
        if (error != nullptr) {
            *error = "robot backend is not initialized";
        }
        return false;
    }
    if (!std::isfinite(now_seconds) || !std::isfinite(freshness_timeout_seconds) ||
        freshness_timeout_seconds <= 0.0) {
        if (error != nullptr) {
            *error = "invalid motor connection freshness parameters";
        }
        return false;
    }

    // The constructor sends one state request, but a slow CAN/serial path can
    // deliver that response after initialization returns.  Re-issuing the
    // read-only query here makes the startup result deterministic without
    // sending a motor command.
    robot_->send_get_motor_state_cmd();

    MotorSnapshotArray snapshots{};
    if (!readMotorSnapshots(*robot_, snapshots, error)) {
        return false;
    }

    status.reserve(kMotorCount);
    for (std::size_t i = 0U; i < kMotorCount; ++i) {
        const MotorSnapshot& snapshot = snapshots[i];
        MotorConnectionStatus current{};
        current.index = i;
        current.id = snapshot.id;
        current.canboard = snapshot.canboard;
        current.canport = snapshot.canport;
        current.name = snapshot.name;
        current.mode = snapshot.state.mode;
        current.fault = snapshot.state.fault;

        current.feedback_received = std::isfinite(snapshot.state.time) &&
                                     snapshot.state.time > 0.0;
        if (current.feedback_received) {
            current.feedback_age_seconds = now_seconds - snapshot.state.time;
        }
        const bool finite_feedback =
            std::isfinite(static_cast<double>(snapshot.state.position)) &&
            std::isfinite(static_cast<double>(snapshot.state.velocity)) &&
            std::isfinite(static_cast<double>(snapshot.state.torque));
        current.connected = current.feedback_received && finite_feedback &&
                            std::isfinite(current.feedback_age_seconds) &&
                            current.feedback_age_seconds >= -0.10 &&
                            current.feedback_age_seconds <=
                                freshness_timeout_seconds;
        status.push_back(std::move(current));
    }
    return true;
}

bool RobotBackend::requestMotorFeedback(std::string* error)
{
    if (error != nullptr) {
        error->clear();
    }
    if (!initialized()) {
        if (error != nullptr) {
            *error = "robot backend is not initialized";
        }
        return false;
    }

    // get_motor_feedback_snapshots() is deliberately a value-only cache read.
    // Deployment must keep polling the controllers after startup as well;
    // otherwise the cached timestamp expires while the control loop continues
    // to consume the last frame.
    robot_->send_get_motor_state_cmd();
    return true;
}

bool RobotBackend::finiteArray(const JointArray& values) noexcept
{
    for (const double value : values) {
        if (!std::isfinite(value)) {
            return false;
        }
    }
    return true;
}

bool RobotBackend::readJointState(JointArray& position,
                                  JointArray& velocity,
                                  std::string* error)
{
    if (error != nullptr) {
        error->clear();
    }
    if (!initialized()) {
        if (error != nullptr) {
            *error = "robot backend is not initialized";
        }
        return false;
    }

    MotorSnapshotArray snapshots{};
    if (!readMotorSnapshots(*robot_, snapshots, error)) {
        return false;
    }

    JointArray candidate_position{};
    JointArray candidate_velocity{};
    const double joint_limit_margin =
        config_.feedback_joint_limit_margin;
    for (std::size_t i = 0U; i < kMotorCount; ++i) {
        std::string status_error;
        if (!motorFeedbackStatusHealthy(
                snapshots[i].state.mode, snapshots[i].state.fault,
                snapshots[i].position_limit, snapshots[i].torque_limit,
                config_.feedback_mode_verified,
                config_.allowed_feedback_modes, &status_error,
                config_.reference_project_compatibility)) {
            if (error != nullptr) {
                *error = status_error + " at index " + std::to_string(i);
            }
            return false;
        }
        const motor_back_t& feedback = snapshots[i].state;
        if (!std::isfinite(static_cast<double>(feedback.position)) ||
            !std::isfinite(static_cast<double>(feedback.velocity)) ||
            !std::isfinite(static_cast<double>(feedback.torque))) {
            if (error != nullptr) {
                *error = "invalid motor feedback at index " + std::to_string(i);
            }
            return false;
        }

        candidate_position[i] =
            static_cast<double>(feedback.position) * config_.direction[i] +
            config_.motor_zero_angles[i];
        candidate_velocity[i] =
            static_cast<double>(feedback.velocity) * config_.direction[i];
        if (!std::isfinite(candidate_position[i]) ||
            !std::isfinite(candidate_velocity[i]) ||
            candidate_position[i] < config_.joint_lower[i] - joint_limit_margin ||
            candidate_position[i] > config_.joint_upper[i] + joint_limit_margin) {
            if (error != nullptr) {
                *error = "motor feedback is outside configured joint limits at index " +
                         std::to_string(i);
            }
            return false;
        }
    }

    position = candidate_position;
    velocity = candidate_velocity;
    return true;
}

bool RobotBackend::sendTargets(const JointArray& target,
                               const JointArray& kp,
                               const JointArray& kd,
                               std::string* error)
{
    if (error != nullptr) {
        error->clear();
    }
    if (!initialized()) {
        if (error != nullptr) {
            *error = "robot backend is not initialized";
        }
        return false;
    }
    if (!finiteArray(target) || !finiteArray(kp) || !finiteArray(kd)) {
        if (error != nullptr) {
            *error = "non-finite motor target or gain";
        }
        return false;
    }

    const std::uint64_t topology_generation = robot_->topology_generation();
    MotorSnapshotArray snapshots{};
    if (!readMotorSnapshots(*robot_, snapshots, error) ||
        topology_generation != robot_->topology_generation()) {
        if (error != nullptr && error->empty()) {
            *error = "motor topology changed while reading feedback";
        }
        return false;
    }

    for (std::size_t i = 0U; i < kMotorCount; ++i) {
        if (kp[i] < 0.0 || kd[i] < 0.0 || kp[i] > config_.max_kp ||
            kd[i] > config_.max_kd) {
            if (error != nullptr) {
                *error = "motor gain violates safety ceiling at index " +
                         std::to_string(i);
            }
            return false;
        }
        if (topology_generation != robot_->topology_generation()) {
            if (error != nullptr) {
                *error = "motor topology changed while staging commands";
            }
            return false;
        }
        std::string status_error;
        if (!motorFeedbackStatusHealthy(
                snapshots[i].state.mode, snapshots[i].state.fault,
                snapshots[i].position_limit, snapshots[i].torque_limit,
                config_.feedback_mode_verified,
                config_.allowed_feedback_modes, &status_error,
                config_.reference_project_compatibility)) {
            if (error != nullptr) {
                *error = status_error + " at index " + std::to_string(i);
            }
            return false;
        }
        const double joint_limit_margin = config_.feedback_joint_limit_margin;
        if (target[i] < config_.joint_lower[i] - joint_limit_margin ||
            target[i] > config_.joint_upper[i] + joint_limit_margin) {
            if (error != nullptr) {
                *error = "motor target violates joint limits at index " +
                         std::to_string(i);
            }
            return false;
        }
        // Match the reference project's sendUrdfTargets(): a target that is
        // within the compatibility margin is clamped to the real URDF limit
        // before converting to the motor frame. This prevents a first
        // interpolation sample just outside the limit from faulting the
        // whole stand transition.
        const double limited_target = std::clamp(
            target[i], config_.joint_lower[i], config_.joint_upper[i]);
        const double motor_target =
            (limited_target - config_.motor_zero_angles[i]) *
            static_cast<double>(config_.direction[i]);
        const motor_back_t& feedback = snapshots[i].state;
        const double urdf_position =
            static_cast<double>(feedback.position) * config_.direction[i] +
            config_.motor_zero_angles[i];
        if (!std::isfinite(urdf_position) ||
            (!config_.reference_project_compatibility &&
             std::abs(limited_target - urdf_position) >
                 config_.max_target_position_error)) {
            if (error != nullptr) {
                *error = "motor target tracking error is too large at index " +
                         std::to_string(i);
            }
            return false;
        }
        double motor_velocity = 0.0;
        if (std::isfinite(static_cast<double>(feedback.velocity))) {
            motor_velocity = static_cast<double>(feedback.velocity) *
                             static_cast<double>(config_.direction[i]);
        }

        double torque_feedforward = -config_.joint_damping[i] * motor_velocity;
        constexpr double kFrictionDeadband = 0.1;
        if (std::abs(motor_velocity) > kFrictionDeadband) {
            torque_feedforward -= config_.joint_frictionloss[i] *
                                  std::copysign(1.0, motor_velocity);
        }
        if (kp[i] == 0.0 && kd[i] == 0.0) {
            torque_feedforward = 0.0;
        }

        if (!robot_->set_motor_pd_command(
                i, static_cast<float>(motor_target), 0.0F,
                static_cast<float>(torque_feedforward), static_cast<float>(kp[i]),
                static_cast<float>(kd[i]))) {
            if (error != nullptr) {
                *error = "failed to stage motor command at index " +
                         std::to_string(i);
            }
            return false;
        }
    }

    // set_motor_pd_command() only stages each per-motor command in the SDK.
    // motor_send_2() is the existing transport boundary that serializes and
    // transmits the staged commands to every CAN port.
    if (topology_generation != robot_->topology_generation()) {
        if (error != nullptr) {
            *error = "motor topology changed before command send";
        }
        return false;
    }
    bool sent = false;
    for (int attempt = 0; attempt < 10 && !sent; ++attempt) {
        sent = robot_->motor_send_2();
        if (!sent) {
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
    }
    if (!sent) {
        if (error != nullptr) {
            *error = "motor command transport send failed";
        }
        return false;
    }
    return true;
}

bool RobotBackend::stopAndFlush(const unsigned int repetitions)
{
    return initialized() && robot_->stop_and_flush(repetitions);
}

bool RobotBackend::feedbackHealthy(const double now_seconds,
                                   const double timeout_seconds,
                                   const double position_threshold,
                                   const double velocity_threshold,
                                   std::string* error)
{
    if (error != nullptr) {
        error->clear();
    }
    if (!initialized() || !std::isfinite(now_seconds) ||
        !std::isfinite(timeout_seconds) || timeout_seconds <= 0.0) {
        if (error != nullptr) {
            *error = "invalid robot feedback health inputs";
        }
        return false;
    }

    MotorSnapshotArray snapshots{};
    if (!readMotorSnapshots(*robot_, snapshots, error)) {
        return false;
    }

    for (std::size_t i = 0U; i < kMotorCount; ++i) {
        std::string status_error;
        if (!motorFeedbackStatusHealthy(
                snapshots[i].state.mode, snapshots[i].state.fault,
                snapshots[i].position_limit, snapshots[i].torque_limit,
                config_.feedback_mode_verified,
                config_.allowed_feedback_modes, &status_error,
                config_.reference_project_compatibility)) {
            if (error != nullptr) {
                *error = status_error + " at index " + std::to_string(i);
            }
            return false;
        }
        const motor_back_t& feedback = snapshots[i].state;
        if (!std::isfinite(static_cast<double>(feedback.position)) ||
            !std::isfinite(static_cast<double>(feedback.velocity)) ||
            !std::isfinite(static_cast<double>(feedback.torque)) ||
            !std::isfinite(static_cast<double>(feedback.time))) {
            if (error != nullptr) {
                *error = "invalid motor feedback at index " + std::to_string(i);
            }
            return false;
        }
        const double age = now_seconds - static_cast<double>(feedback.time);
        const double urdf_position =
            static_cast<double>(feedback.position) * config_.direction[i] +
            config_.motor_zero_angles[i];
        const double joint_limit_margin = config_.feedback_joint_limit_margin;
        if (feedback.time <= 0.0 || age < -0.05 || age > timeout_seconds ||
            std::abs(urdf_position) > position_threshold ||
            std::abs(static_cast<double>(feedback.velocity)) > velocity_threshold ||
            urdf_position < config_.joint_lower[i] - joint_limit_margin ||
            urdf_position > config_.joint_upper[i] + joint_limit_margin) {
            if (error != nullptr) {
                *error = "motor feedback health check failed at index " +
                         std::to_string(i);
            }
            return false;
        }
    }
    return true;
}

}  // namespace quadruped_deploy

// RI-4530 SuperMimic 策略的 ROS 2 部署协调节点。机器人型号由启动参数选择；它是唯一高层部署进程，拥有机器人传输，运行 1 kHz 指令循环和 50 Hz 策略循环。

#include <quadruped_common/parameters.h>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <sim2real_msg/msg/joy.hpp>

#include <quadruped_fsm/control_state_machine.h>
#include <quadruped_fsm/flip_trajectory.h>
#include <quadruped_fsm/joystick_interpreter.h>
#include <quadruped_fsm/pose_interpolator.h>
#include <quadruped_policy/observation_builder.h>
#include <quadruped_policy/observation_history.h>
#include <quadruped_policy/policy_profile.h>
#include <quadruped_policy/policy_types.h>
#include <quadruped_policy/rknn_policy_runner.h>
#include <quadruped_policy/vision_policy_runner.h>
#include <quadruped_flip_policy/flip_rknn_policy_runner.h>

#include "quadruped_deploy/robot_backend.h"
#include "quadruped_deploy/command_limiter.h"
#include "quadruped_deploy/depth_preprocessor.h"
#include "quadruped_deploy/obs_recorder.h"
#include "quadruped_deploy/observation_synchronizer.h"
#include "quadruped_deploy/safety_monitor.h"

#include <algorithm>
#include <array>
#include <atomic>
#include <cctype>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <limits>
#include <memory>
#include <mutex>
#include <sstream>
#include <ctime>
#include <condition_variable>
#include <deque>
#include <string>
#include <thread>
#include <vector>

namespace quadruped_deploy
{
namespace
{

using JointArray = std::array<double, kMotorCount>;
using quadruped_fsm::ControlState;
using quadruped_fsm::usesPolicy;
static_assert(ObservationSynchronizer::kJointCount == kMotorCount,
              "observation synchronization must cover every motor");
static_assert(kObsActionSize == quadruped_policy::kActionSize,
              "observation log action width must match the action contract");
static_assert(kObsJointCount == kCommandJointCount,
              "observation log joint width must match the command contract");

constexpr double kFlipRecoveryDurationScale = 0.10;
constexpr double kRollMotionDurationSeconds = 6.0;
constexpr double kRollExecutionTimeoutSeconds = 7.0;

bool isPostureState(const ControlState state) noexcept
{
    return state == ControlState::HANDSTAND_ACTIVE ||
           state == ControlState::INVERTED_ACTIVE;
}

constexpr std::uint64_t packState(const ControlState state, const std::uint64_t generation) noexcept
{
    return (generation << 8U) | static_cast<std::uint8_t>(state);
}

constexpr ControlState unpackState(const std::uint64_t snapshot) noexcept
{
    return static_cast<ControlState>(snapshot & 0xffU);
}

constexpr std::uint64_t unpackGeneration(const std::uint64_t snapshot) noexcept
{
    return snapshot >> 8U;
}

template <typename T, std::size_t N>
bool readArrayParam(const rclcpp::Node::SharedPtr& nh,
                    const std::string& name,
                    std::array<T, N>& destination,
                    const bool required,
                    std::string& error)
{
    std::vector<T> values;
    if (!quadruped_common::get_param(nh, name, values)) {
        if (required) {
            error = "missing parameter: " + name;
            return false;
        }
        return true;
    }
    if (values.size() != N) {
        error = "parameter " + name + " must contain " + std::to_string(N) +
                " values";
        return false;
    }
    for (std::size_t index = 0U; index < N; ++index) {
        destination[index] = values[index];
    }
    return true;
}

template <std::size_t N>
bool finiteArray(const std::array<double, N>& values) noexcept
{
    for (const double value : values) {
        if (!std::isfinite(value)) {
            return false;
        }
    }
    return true;
}

double finiteOrZero(const double value) noexcept
{
    return std::isfinite(value) ? value : 0.0;
}

double monotonicSeconds() noexcept
{
    return std::chrono::duration<double>(
        std::chrono::steady_clock::now().time_since_epoch()).count();
}

struct PolicyFeedbackTiming
{
    JointFeedbackInfo previous_feedback{};
    std::uint64_t generation{0U};
    double window_started{0.0};
    double previous_policy_started{0.0};
    double max_feedback_age{0.0};
    double max_feedback_span{0.0};
    double max_imu_age{0.0};
    double max_policy_period{0.0};
    double max_inference_time{0.0};
    double max_sync_age{0.0};
    double max_sync_source_age{0.0};
    double max_sync_bracket{0.0};
    std::size_t oldest_joint{0U};
    std::uint64_t frames{0U};
    std::uint64_t repeated{0U};
    std::uint64_t compared{0U};
    std::uint64_t missing{0U};
    bool have_previous{false};
};

double clampFinite(const double value,
                   const double lower,
                   const double upper) noexcept
{
    return std::clamp(finiteOrZero(value), lower, upper);
}

}  // 命名空间结束。

struct DeployConfig
{
    std::array<std::string, kMotorCount> joint_names{};
    std::array<int, kMotorCount> direction{};
    JointArray default_angles{};
    JointArray motor_zero_angles{};
    JointArray sit_angles{};
    JointArray kp{};
    JointArray kd{};
    JointArray joint_lower{};
    JointArray joint_upper{};

    double pd_hz{1000.0};
    double rl_hz{50.0};
    double stand_duration{3.0};
    double sit_duration{3.0};
    double command_timeout{0.20};
    double joystick_timeout{0.20};
    double imu_timeout{0.20};
    double motor_feedback_timeout{0.15};
    double motor_position_threshold{50.0};
    double motor_velocity_threshold{100.0};
    double motor_startup_grace{1.0};
    double safety_monitor_hz{50.0};
    double get_up_fallen_gravity_z_threshold{-0.20};
    double get_up_upright_gravity_z_threshold{-0.80};
    double get_up_fallen_confirm_seconds{0.20};
    double get_up_upright_confirm_seconds{0.50};
    double get_up_angular_speed_threshold{1.5};
    unsigned int stop_repetitions{3U};
    bool motor_protection_enabled{true};
    bool feedback_mode_verified{false};
    bool reference_project_compatibility{true};
    bool require_healthy_imu_for_enable{true};
    bool use_joystick_command{true};
    bool board_runtime_verified{false};
    bool cpu_runtime_verified{false};
    std::string policy_backend{"npu"};
    std::string vision_policy_backend{"npu"};
    bool vision_policy_enabled{false};
    std::string vision_policy_model_path;
    std::string vision_policy_metadata_path;
    std::string vision_policy_source_robot{"ri_4438"};
    std::string vision_depth_topic{"/camera/camera/depth/image_rect_raw"};
    double vision_depth_timeout{0.25};
    JointArray default_joint_position{0.0, 0.9, -1.8, 0.0, 0.9, -1.8,
                                     0.0, 0.9, -1.8, 0.0, 0.9, -1.8};
    JointArray action_scale{0.25, 0.5, 0.5, 0.25, 0.5, 0.5,
                            0.25, 0.5, 0.5, 0.25, 0.5, 0.5};

    // 观测日志默认启用，使每次运行留下记录；写线程不阻塞策略循环，参见 ObsRecorder。
    bool obs_logging_enabled{true};
    std::string obs_logging_save_path;
    double obs_logging_max_storage_gb{0.5};

    double max_kp{35.0};
    double max_kd{3.0};
    double flip_torque_limit_nm{10.0};
    double max_target_position_error{0.50};
    double max_action_magnitude{2.0};
    double max_action_rate_per_second{10.0};
    double max_target_rate_rad_per_second{4.0};
    double joint_limit_margin_rad{0.02};
    std::array<bool, 256U> allowed_feedback_modes{};

    double joy_deadzone{0.10};
    double joy_vel_x_limit{1.0};
    double joy_vel_y_limit{1.0};
    double joy_ang_limit{1.0};
    bool joy_invert_vel_x{false};
    bool joy_invert_vel_y{false};
    bool joy_invert_ang{false};
    double button_threshold{0.5};
    double trigger_threshold{0.5};
    bool trigger_pressed_when_negative{false};

    std::string policy_name;
    std::string policy_config_path;
    std::string policy_model_path;
    std::string roll_policy_name;
    std::string roll_policy_config_path;
    std::string roll_left_policy_model_path;
    std::string roll_right_policy_model_path;
    std::string get_up_policy_name;
    std::string get_up_policy_config_path;
    std::string get_up_policy_model_path;
    bool handstand_enabled{false};
    std::string handstand_policy_config_path;
    std::string handstand_policy_model_path;
    bool inverted_enabled{false};
    std::string inverted_policy_name;
    std::string inverted_policy_config_path;
    std::string inverted_policy_model_path;
    std::string flip_policy_dir;
    std::string flip_policy_model_path;
    std::string flip_reference_path;
    std::string flip_policy_config_path;

    bool loadFromRos(const rclcpp::Node::SharedPtr& nh)
    {
        std::string error;
        int stop_repetitions_param = static_cast<int>(stop_repetitions);
        std::vector<int> allowed_feedback_mode_values;
        if (!readArrayParam(nh, "joint_names", joint_names, true, error) ||
            !readArrayParam(nh, "direction", direction, true, error) ||
            !readArrayParam(nh, "motor_zero_angles", motor_zero_angles,
                            true, error) ||
            !readArrayParam(nh, "sit_angles", sit_angles, true, error) ||
            !readArrayParam(nh, "kp", kp, true, error) ||
            !readArrayParam(nh, "kd", kd, true, error) ||
            !readArrayParam(nh, "joint_lower", joint_lower, true, error) ||
            !readArrayParam(nh, "joint_upper", joint_upper, true, error)) {
            RCLCPP_ERROR(rclcpp::get_logger("quadruped_deploy"), "[Config] %s", error.c_str());
            return false;
        }
        quadruped_common::param(nh, "pd_hz", pd_hz, pd_hz);
        quadruped_common::param(nh, "rl_hz", rl_hz, rl_hz);
        quadruped_common::param(nh, "stand_duration", stand_duration, stand_duration);
        quadruped_common::param(nh, "sit_duration", sit_duration, sit_duration);
        quadruped_common::param(nh, "command/timeout_sec", command_timeout, command_timeout);
        quadruped_common::param(nh, "motor_protection/enabled", motor_protection_enabled,
                 motor_protection_enabled);
        quadruped_common::param(nh, "motor_protection/timeout_sec", motor_feedback_timeout,
                 motor_feedback_timeout);
        quadruped_common::param(nh, "motor_protection/position_threshold", motor_position_threshold,
                 motor_position_threshold);
        quadruped_common::param(nh, "motor_protection/velocity_threshold", motor_velocity_threshold,
                 motor_velocity_threshold);
        quadruped_common::param(nh, "motor_protection/startup_grace_sec", motor_startup_grace,
                 motor_startup_grace);
        quadruped_common::param(nh, "motor_protection/feedback_mode_verified",
                 feedback_mode_verified, feedback_mode_verified);
        quadruped_common::get_param(nh, "motor_protection/allowed_feedback_modes",
                    allowed_feedback_mode_values);
        quadruped_common::param(nh, "safety/imu_timeout_sec", imu_timeout, imu_timeout);
        quadruped_common::param(nh, "safety/monitor_hz", safety_monitor_hz, safety_monitor_hz);
        quadruped_common::param(nh, "get_up/fallen_gravity_z_threshold", get_up_fallen_gravity_z_threshold, get_up_fallen_gravity_z_threshold);
        quadruped_common::param(nh, "get_up/upright_gravity_z_threshold", get_up_upright_gravity_z_threshold, get_up_upright_gravity_z_threshold);
        quadruped_common::param(nh, "get_up/fallen_confirm_seconds", get_up_fallen_confirm_seconds, get_up_fallen_confirm_seconds);
        quadruped_common::param(nh, "get_up/upright_confirm_seconds", get_up_upright_confirm_seconds, get_up_upright_confirm_seconds);
        quadruped_common::param(nh, "get_up/angular_speed_threshold", get_up_angular_speed_threshold, get_up_angular_speed_threshold);
        quadruped_common::param(nh, "safety/stop_repetitions", stop_repetitions_param,
                 stop_repetitions_param);
        quadruped_common::param(nh, "safety/joystick_timeout_sec", joystick_timeout,
                 joystick_timeout);
        quadruped_common::param(nh, "safety/max_kp", max_kp, max_kp);
        quadruped_common::param(nh, "safety/max_kd", max_kd, max_kd);
        quadruped_common::param(nh, "safety/flip_torque_limit_nm",
                 flip_torque_limit_nm, flip_torque_limit_nm);
        quadruped_common::param(nh, "safety/max_target_position_error_rad",
                 max_target_position_error, max_target_position_error);
        quadruped_common::param(nh, "safety/max_action_magnitude", max_action_magnitude,
                 max_action_magnitude);
        quadruped_common::param(nh, "safety/max_action_rate_per_second",
                 max_action_rate_per_second, max_action_rate_per_second);
        quadruped_common::param(nh, "safety/max_target_rate_rad_per_second",
                 max_target_rate_rad_per_second,
                 max_target_rate_rad_per_second);
        quadruped_common::param(nh, "safety/joint_limit_margin_rad", joint_limit_margin_rad,
                 joint_limit_margin_rad);
        quadruped_common::param(nh, "safety/reference_project_compatibility",
                 reference_project_compatibility,
                 reference_project_compatibility);
        quadruped_common::param(nh, "policy_metadata/board_runtime_verified",
                 board_runtime_verified, board_runtime_verified);
        quadruped_common::param(nh, "policy_metadata/cpu_runtime_verified",
                 cpu_runtime_verified, cpu_runtime_verified);
        quadruped_common::param(nh, "policy_backend", policy_backend,
                 policy_backend);
        quadruped_common::param(nh, "vision_policy_backend",
                 vision_policy_backend, vision_policy_backend);
        quadruped_common::param(nh, "vision_policy/enabled", vision_policy_enabled,
                 vision_policy_enabled);
        quadruped_common::param(nh, "vision_policy/model_path",
                 vision_policy_model_path, vision_policy_model_path);
        quadruped_common::param(nh, "vision_policy/metadata_path",
                 vision_policy_metadata_path, vision_policy_metadata_path);
        quadruped_common::param(nh, "vision_policy/source_robot",
                 vision_policy_source_robot, vision_policy_source_robot);
        quadruped_common::param(nh, "vision_policy/depth_topic",
                 vision_depth_topic, vision_depth_topic);
        quadruped_common::param(nh, "vision_policy/depth_timeout_sec",
                 vision_depth_timeout, vision_depth_timeout);
        std::transform(policy_backend.begin(), policy_backend.end(),
                       policy_backend.begin(), [](const unsigned char value) {
                           return static_cast<char>(std::tolower(value));
                       });
        std::transform(vision_policy_backend.begin(), vision_policy_backend.end(),
                       vision_policy_backend.begin(), [](const unsigned char value) {
                           return static_cast<char>(std::tolower(value));
                       });
        if (policy_backend != "cpu" && policy_backend != "npu") {
            RCLCPP_ERROR(rclcpp::get_logger("quadruped_deploy"),
                         "[Config] policy_backend must be cpu or npu");
            return false;
        }
        if (vision_policy_backend != "gpu" && vision_policy_backend != "npu") {
            RCLCPP_ERROR(rclcpp::get_logger("quadruped_deploy"),
                         "[Config] vision_policy_backend must be gpu or npu");
            return false;
        }
        if (vision_policy_enabled &&
            (vision_policy_model_path.empty() || vision_policy_metadata_path.empty() ||
             vision_policy_source_robot.empty() || vision_depth_topic.empty() ||
             !std::isfinite(vision_depth_timeout) ||
             vision_depth_timeout <= 0.0)) {
            RCLCPP_ERROR(rclcpp::get_logger("quadruped_deploy"),
                         "[Config] vision policy requires model/metadata paths, source robot, depth topic and a positive timeout");
            return false;
        }
        std::vector<double> default_joint_position_values(default_joint_position.begin(),
                                                          default_joint_position.end());
        std::vector<double> action_scale_values(action_scale.begin(), action_scale.end());
        quadruped_common::param(nh, "default_joint_position",
                 default_joint_position_values, default_joint_position_values);
        quadruped_common::param(nh, "action_scale", action_scale_values,
                 action_scale_values);
        if (default_joint_position_values.size() != kMotorCount ||
            action_scale_values.size() != kMotorCount) {
            RCLCPP_ERROR(rclcpp::get_logger("quadruped_deploy"),
                         "[Config] default_joint_position/action_scale must contain 12 values");
            return false;
        }
        std::copy(default_joint_position_values.begin(), default_joint_position_values.end(),
                  default_joint_position.begin());
        std::copy(action_scale_values.begin(), action_scale_values.end(), action_scale.begin());
        quadruped_common::param(nh, "fsm/require_healthy_imu_for_enable",
                 require_healthy_imu_for_enable, require_healthy_imu_for_enable);

        quadruped_common::param(nh, "command/use_joystick", use_joystick_command,
                 use_joystick_command);
        quadruped_common::param(nh, "joystick/deadzone", joy_deadzone, joy_deadzone);
        quadruped_common::param(nh, "joystick/vel_x_limit", joy_vel_x_limit, joy_vel_x_limit);
        quadruped_common::param(nh, "joystick/vel_y_limit", joy_vel_y_limit, joy_vel_y_limit);
        quadruped_common::param(nh, "joystick/ang_limit", joy_ang_limit, joy_ang_limit);
        quadruped_common::param(nh, "joystick/invert_vel_x", joy_invert_vel_x, joy_invert_vel_x);
        quadruped_common::param(nh, "joystick/invert_vel_y", joy_invert_vel_y, joy_invert_vel_y);
        quadruped_common::param(nh, "joystick/invert_ang", joy_invert_ang, joy_invert_ang);
        quadruped_common::param(nh, "joystick/button_threshold", button_threshold, button_threshold);
        quadruped_common::param(nh, "joystick/trigger_threshold", trigger_threshold,
                 trigger_threshold);
        quadruped_common::param(nh, "joystick/trigger_pressed_when_negative",
                 trigger_pressed_when_negative, trigger_pressed_when_negative);

        quadruped_common::param(nh, "policy_name", policy_name, std::string());
        quadruped_common::param(nh, "policy_config_path", policy_config_path, std::string());
        quadruped_common::param(nh, "policy_model_path", policy_model_path, std::string());
        quadruped_common::param(nh, "roll_policy_name", roll_policy_name, std::string());
        quadruped_common::param(nh, "roll_policy_config_path", roll_policy_config_path, std::string());
        quadruped_common::param(nh, "roll_left_policy_model_path", roll_left_policy_model_path, std::string());
        quadruped_common::param(nh, "roll_right_policy_model_path", roll_right_policy_model_path, std::string());
        quadruped_common::param(nh, "get_up_policy_name", get_up_policy_name, std::string());
        quadruped_common::param(nh, "get_up_policy_config_path", get_up_policy_config_path, std::string());
        quadruped_common::param(nh, "get_up_policy_model_path", get_up_policy_model_path, std::string());
        quadruped_common::param(nh, "handstand_enabled", handstand_enabled, false);
        quadruped_common::param(nh, "inverted_enabled", inverted_enabled, false);
        quadruped_common::param(nh, "inverted_policy_name", inverted_policy_name, std::string());
        quadruped_common::param(nh, "inverted_policy_config_path", inverted_policy_config_path, std::string());
        quadruped_common::param(nh, "inverted_policy_model_path", inverted_policy_model_path, std::string());
        if (handstand_enabled &&
            (rl_hz != 50.0 ||
             !use_joystick_command ||
             !quadruped_common::get_param(nh, "handstand_policy_config_path", handstand_policy_config_path) ||
             !quadruped_common::get_param(nh, "handstand_policy_model_path", handstand_policy_model_path))) {
            RCLCPP_ERROR(rclcpp::get_logger("quadruped_deploy"),
                         "[Config] handstand requires a 50 Hz policy loop, joystick and profile/model paths");
            return false;
        }
        quadruped_common::param(nh, "flip_policy_dir", flip_policy_dir, std::string());
        quadruped_common::param(nh, "flip_policy_model_path", flip_policy_model_path, std::string());
        quadruped_common::param(nh, "flip_reference_path", flip_reference_path, std::string());
        quadruped_common::param(nh, "flip_policy_config_path", flip_policy_config_path, std::string());
        if (policy_name.empty() || policy_config_path.empty() ||
            policy_model_path.empty() || roll_policy_name.empty() ||
            roll_policy_config_path.empty() || roll_left_policy_model_path.empty() ||
            roll_right_policy_model_path.empty() ||
            get_up_policy_name.empty() || get_up_policy_config_path.empty() ||
            get_up_policy_model_path.empty() || inverted_policy_name.empty() ||
            inverted_policy_config_path.empty() || inverted_policy_model_path.empty()) {
            RCLCPP_ERROR(rclcpp::get_logger("quadruped_deploy"),
                         "[Config] trot/roll/get-up policy names, configs, and models are required");
            return false;
        }
        const std::string model_extension =
            std::filesystem::path(policy_model_path).extension().string();
        const std::string expected_extension =
            policy_backend == "cpu" ? ".onnx" : ".rknn";
        if (model_extension != expected_extension) {
            RCLCPP_ERROR(rclcpp::get_logger("quadruped_deploy"),
                         "[Config] policy_backend=%s requires a %s model, got %s",
                         policy_backend.c_str(), expected_extension.c_str(),
                         policy_model_path.c_str());
            return false;
        }
        if (vision_policy_enabled) {
            const std::string vision_model_extension =
                std::filesystem::path(vision_policy_model_path)
                    .extension().string();
            const std::string expected_vision_extension =
                vision_policy_backend == "gpu" ? ".onnx" : ".rknn";
            if (vision_model_extension != expected_vision_extension) {
                RCLCPP_ERROR(
                    rclcpp::get_logger("quadruped_deploy"),
                    "[Config] vision_policy_backend=%s requires a %s model, got %s",
                    vision_policy_backend.c_str(),
                    expected_vision_extension.c_str(),
                    vision_policy_model_path.c_str());
                return false;
            }
        }

        // 观测日志默认保存到共享 Sim2Real 日志根目录，无需修改启动文件即可留下运行记录。
        const char* home = std::getenv("HOME");
        const std::string default_log_root =
            (home != nullptr && home[0] != '\0')
                ? std::string(home) + "/sim2real_logs"
                : std::string("/tmp/sim2real_logs");
        quadruped_common::param(nh, "obs_logging/save_path", obs_logging_save_path,
                 default_log_root);
        quadruped_common::param(nh, "obs_logging/enabled", obs_logging_enabled, true);
        quadruped_common::param(nh, "obs_logging/max_storage_gb", obs_logging_max_storage_gb, 0.5);
        if (obs_logging_enabled &&
            (!(obs_logging_max_storage_gb >= 0.0))) {
            RCLCPP_ERROR(rclcpp::get_logger("quadruped_deploy"), "[Config] obs_logging/max_storage_gb must not be negative");
            return false;
        }

        if (!finiteArray(motor_zero_angles) || !finiteArray(sit_angles) ||
            !finiteArray(kp) || !finiteArray(kd) ||
            !finiteArray(joint_lower) || !finiteArray(joint_upper)) {
            RCLCPP_ERROR(rclcpp::get_logger("quadruped_deploy"), "[Config] non-finite control parameter");
            return false;
        }
        for (const int mode : allowed_feedback_mode_values) {
            if (mode < 0 || mode > 255) {
                RCLCPP_ERROR(rclcpp::get_logger("quadruped_deploy"), "[Config] feedback mode %d is outside uint8 range", mode);
                return false;
            }
            allowed_feedback_modes[static_cast<std::size_t>(mode)] = true;
        }
        if (feedback_mode_verified && allowed_feedback_mode_values.empty()) {
            RCLCPP_ERROR(rclcpp::get_logger("quadruped_deploy"), "[Config] verified feedback mode requires a non-empty "
                      "motor_protection/allowed_feedback_modes list");
            return false;
        }
        for (std::size_t i = 0U; i < kMotorCount; ++i) {
            if ((direction[i] != 1 && direction[i] != -1) ||
                joint_lower[i] > joint_upper[i] || kp[i] < 0.0 || kd[i] < 0.0) {
                RCLCPP_ERROR(rclcpp::get_logger("quadruped_deploy"), "[Config] invalid joint/gain parameter at index %zu", i);
                return false;
            }
        }
        const bool finite_positive =
            std::isfinite(pd_hz) && pd_hz > 0.0 && std::isfinite(rl_hz) &&
            rl_hz > 0.0 && std::isfinite(stand_duration) &&
            stand_duration >= 0.0 && std::isfinite(sit_duration) &&
            sit_duration >= 0.0 && std::isfinite(command_timeout) &&
            command_timeout > 0.0 && std::isfinite(imu_timeout) &&
            imu_timeout > 0.0 && std::isfinite(motor_feedback_timeout) &&
            motor_feedback_timeout > 0.0 && std::isfinite(safety_monitor_hz) &&
            safety_monitor_hz > 0.0;
        if (!finite_positive || motor_position_threshold <= 0.0 ||
            motor_velocity_threshold <= 0.0 || motor_startup_grace < 0.0 ||
            !std::isfinite(get_up_fallen_gravity_z_threshold) ||
            !std::isfinite(get_up_upright_gravity_z_threshold) ||
            get_up_fallen_gravity_z_threshold <= get_up_upright_gravity_z_threshold ||
            !std::isfinite(get_up_fallen_confirm_seconds) || get_up_fallen_confirm_seconds <= 0.0 ||
            !std::isfinite(get_up_upright_confirm_seconds) || get_up_upright_confirm_seconds <= 0.0 ||
            !std::isfinite(get_up_angular_speed_threshold) || get_up_angular_speed_threshold <= 0.0 ||
            stop_repetitions_param <= 0 || !std::isfinite(joystick_timeout) ||
            joystick_timeout <= 0.0 ||
            !std::isfinite(vision_depth_timeout) || vision_depth_timeout <= 0.0 ||
            !std::isfinite(max_kp) || max_kp <= 0.0 ||
            !std::isfinite(max_kd) || max_kd <= 0.0 ||
            !std::isfinite(flip_torque_limit_nm) || flip_torque_limit_nm <= 0.0 ||
            flip_torque_limit_nm > 10.0 ||
            !std::isfinite(max_target_position_error) ||
            max_target_position_error <= 0.0 ||
            !std::isfinite(max_action_magnitude) ||
            max_action_magnitude <= 0.0 ||
            !std::isfinite(max_action_rate_per_second) ||
            max_action_rate_per_second <= 0.0 ||
            !std::isfinite(max_target_rate_rad_per_second) ||
            max_target_rate_rad_per_second <= 0.0 ||
            !std::isfinite(joint_limit_margin_rad) ||
            joint_limit_margin_rad < 0.0) {
            RCLCPP_ERROR(rclcpp::get_logger("quadruped_deploy"), "[Config] invalid timing, limit, or safety parameter");
            return false;
        }
        if (!poseWithinJointLimits(sit_angles, joint_lower, joint_upper, &error)) {
            RCLCPP_ERROR(rclcpp::get_logger("quadruped_deploy"), "[Config] sit pose rejected: %s", error.c_str());
            return false;
        }
        if (!gainsWithinLimits(kp, kd, max_kp, max_kd, &error)) {
            RCLCPP_ERROR(rclcpp::get_logger("quadruped_deploy"), "[Config] gain envelope rejected: %s", error.c_str());
            return false;
        }
        stop_repetitions = static_cast<unsigned int>(stop_repetitions_param);

        return true;
    }

    bool actuationPermitted() const noexcept
    {
        // 所有带电状态切换和目标下发共用此门控。任何项目未验证时，节点都保持诊断或停止模式。
        const bool has_allowed_feedback_mode = std::any_of(
            allowed_feedback_modes.begin(), allowed_feedback_modes.end(),
            [](const bool allowed) { return allowed; });
        if (reference_project_compatibility) {
            return motor_protection_enabled;
        }
        return motor_protection_enabled && feedback_mode_verified &&
               has_allowed_feedback_mode;
    }

    bool rlPermitted() const noexcept
    {
        const bool runtime_verified = policy_backend == "cpu"
                                          ? cpu_runtime_verified
                                          : board_runtime_verified;
        return actuationPermitted() &&
               (reference_project_compatibility || runtime_verified);
    }

    bool rollPermitted() const noexcept
    {
        return rlPermitted();
    }

    PolicyCommandLimits commandLimits() const
    {
        PolicyCommandLimits result{};
        result.policy_period_seconds = 1.0 / rl_hz;
        result.max_action_magnitude = max_action_magnitude;
        result.max_action_rate_per_second = max_action_rate_per_second;
        result.max_target_rate_rad_per_second =
            max_target_rate_rad_per_second;
        result.joint_limit_margin_rad = joint_limit_margin_rad;
        result.reference_project_compatibility = reference_project_compatibility;
        result.joint_lower = joint_lower;
        result.joint_upper = joint_upper;
        return result;
    }

    bool applyPolicyProfile(const quadruped_policy::PolicyProfile& profile,
                            std::string& error)
    {
        for (std::size_t i = 0U; i < kMotorCount; ++i) {
            const double position =
                static_cast<double>(profile.default_joint_position[i]);
            if (!std::isfinite(position) || position < joint_lower[i] ||
                position > joint_upper[i]) {
                error = "policy default_joint_position violates joint limits at " +
                        std::to_string(i);
                return false;
            }
            default_angles[i] = position;
        }
        error.clear();
        return true;
    }

    RobotBackendConfig backendConfig() const
    {
        RobotBackendConfig result{};
        result.direction = direction;
        result.motor_zero_angles = motor_zero_angles;
        result.joint_lower = joint_lower;
        result.joint_upper = joint_upper;
        result.allowed_feedback_modes = allowed_feedback_modes;
        result.max_kp = max_kp;
        result.max_kd = max_kd;
        result.max_target_position_error = max_target_position_error;
        result.feedback_joint_limit_margin =
            reference_project_compatibility ? 0.35 : joint_limit_margin_rad;
        result.feedback_mode_verified = feedback_mode_verified;
        result.reference_project_compatibility = reference_project_compatibility;
        return result;
    }
};

class DeployNode
{
public:
    explicit DeployNode(const rclcpp::Node::SharedPtr& nh)
        : nh_(nh), private_nh_(nh),
          fsm_(quadruped_fsm::StateMachineConfig{}),
          joystick_(quadruped_fsm::JoystickConfig{}),
          observation_builder_(), safety_monitor_()
    {
    }

    ~DeployNode()
    {
        stop();
    }

    bool init()
    {
        if (!config_.loadFromRos(private_nh_)) {
            return false;
        }

        quadruped_common::param(private_nh_, "front_flip_enabled", front_flip_enabled_, false);
        std::string policy_error;
        if (!quadruped_policy::PolicyProfile::load(
                config_.policy_config_path, config_.policy_name,
                policy_profile_, &policy_error)) {
            RCLCPP_ERROR(rclcpp::get_logger("quadruped_deploy"), "[Config] policy profile rejected: %s",
                      policy_error.c_str());
            return false;
        }
        policy_profile_.joint_order = config_.joint_names;
        for (std::size_t i = 0U; i < kMotorCount; ++i) {
            policy_profile_.default_joint_position[i] =
                static_cast<float>(config_.default_joint_position[i]);
            policy_profile_.action_scale[i] =
                static_cast<float>(config_.action_scale[i]);
        }
        if (!policy_profile_.validate(&policy_error)) {
            RCLCPP_ERROR(rclcpp::get_logger("quadruped_deploy"),
                         "[Config] shared policy defaults rejected: %s", policy_error.c_str());
            return false;
        }
        if (!config_.applyPolicyProfile(policy_profile_, policy_error)) {
            RCLCPP_ERROR(rclcpp::get_logger("quadruped_deploy"), "[Config] policy/hardware contract rejected: %s",
                      policy_error.c_str());
            return false;
        }
        if (!quadruped_policy::PolicyProfile::load(
                config_.roll_policy_config_path, config_.roll_policy_name,
                roll_policy_profile_, &policy_error)) {
            RCLCPP_ERROR(rclcpp::get_logger("quadruped_deploy"),
                         "[Config] roll policy profile rejected: %s",
                         policy_error.c_str());
            return false;
        }
        if (roll_policy_profile_.phase_period_seconds != kRollMotionDurationSeconds ||
            !roll_policy_profile_.phase_always_active ||
            roll_policy_profile_.moving_command_threshold != 0.0F ||
            roll_policy_profile_.vel_x_min != 0.0F ||
            roll_policy_profile_.vel_x_max != 0.0F ||
            roll_policy_profile_.vel_y_min != 0.0F ||
            roll_policy_profile_.vel_y_max != 0.0F ||
            roll_policy_profile_.ang_min != 0.0F ||
            roll_policy_profile_.ang_max != 0.0F) {
            RCLCPP_ERROR(rclcpp::get_logger("quadruped_deploy"),
                         "[Config] roll policy requires a 6 s continuous phase and zero command limits");
            return false;
        }
        for (std::size_t joint = 0U; joint < kMotorCount; ++joint) {
            if (roll_policy_profile_.joint_order[joint] != config_.joint_names[joint]) {
                RCLCPP_ERROR(rclcpp::get_logger("quadruped_deploy"),
                             "[Config] roll joint_order mismatch at index %zu: expected %s, got %s",
                             joint, config_.joint_names[joint].c_str(),
                             roll_policy_profile_.joint_order[joint].c_str());
                return false;
            }
            if (roll_policy_profile_.default_joint_position[joint] !=
                    policy_profile_.default_joint_position[joint] ||
                roll_policy_profile_.action_scale[joint] !=
                    policy_profile_.action_scale[joint]) {
                RCLCPP_ERROR(rclcpp::get_logger("quadruped_deploy"),
                             "[Config] roll pose/action contract mismatch at joint index %zu",
                             joint);
                return false;
            }
        }
        if (!quadruped_policy::PolicyProfile::load(config_.get_up_policy_config_path, config_.get_up_policy_name, get_up_policy_profile_, &policy_error)) {
            RCLCPP_ERROR(rclcpp::get_logger("quadruped_deploy"), "[Config] get-up policy profile rejected: %s", policy_error.c_str());
            return false;
        }
        get_up_policy_profile_.default_joint_position = policy_profile_.default_joint_position;
        get_up_policy_profile_.action_scale = policy_profile_.action_scale;
        get_up_policy_profile_.joint_order = config_.joint_names;
        if (!get_up_policy_profile_.validate(&policy_error)) {
            RCLCPP_ERROR(rclcpp::get_logger("quadruped_deploy"), "[Config] get-up policy profile rejected after hardware defaults: %s", policy_error.c_str());
            return false;
        }
        if (config_.handstand_enabled) {
            if (!quadruped_policy::PolicyProfile::load(config_.handstand_policy_config_path,
                    "handstand_supermimic", handstand_policy_profile_, &policy_error)) {
                RCLCPP_ERROR(rclcpp::get_logger("quadruped_deploy"),
                             "[Config] handstand policy profile rejected: %s", policy_error.c_str());
                return false;
            }
            handstand_policy_profile_.joint_order = config_.joint_names;
            handstand_policy_ = quadruped_policy::RknnPolicyRunner(
                quadruped_policy::makePolicyBackend(config_.policy_backend));
            if (!handstand_policy_.load(config_.handstand_policy_model_path, handstand_policy_profile_, &policy_error)) {
                RCLCPP_ERROR(rclcpp::get_logger("quadruped_deploy"),
                             "[Deploy] handstand policy rejected: %s", policy_error.c_str());
                return false;
            }
            RCLCPP_INFO(rclcpp::get_logger("quadruped_deploy"),
                        "[Deploy] handstand policy loaded (5 x 48 at 50 Hz): %s",
                        config_.handstand_policy_model_path.c_str());
        }
        if (!quadruped_policy::PolicyProfile::load(config_.inverted_policy_config_path,
                config_.inverted_policy_name, inverted_policy_profile_, &policy_error)) {
            RCLCPP_ERROR(rclcpp::get_logger("quadruped_deploy"),
                         "[Config] inverted policy profile rejected: %s", policy_error.c_str());
            return false;
        }
        inverted_policy_profile_.default_joint_position = policy_profile_.default_joint_position;
        inverted_policy_profile_.action_scale = policy_profile_.action_scale;
        inverted_policy_profile_.joint_order = config_.joint_names;
        if (!inverted_policy_profile_.validate(&policy_error)) {
            RCLCPP_ERROR(rclcpp::get_logger("quadruped_deploy"),
                         "[Config] inverted policy profile rejected after hardware defaults: %s",
                         policy_error.c_str());
            return false;
        }
        if (config_.flip_policy_dir.empty() && !config_.flip_policy_model_path.empty()) {
            config_.flip_policy_dir = std::filesystem::path(config_.flip_policy_model_path).parent_path().string();
        }
        if (config_.flip_policy_dir.empty() || config_.flip_policy_config_path.empty()) {
            RCLCPP_WARN(rclcpp::get_logger("quadruped_deploy"),
                        "[Flip] policy directory/config is not configured; FLIP mode will remain unavailable");
        } else {
            std::vector<std::string> flip_warnings;
            quadruped_flip_policy::JointArray default_position{};
            quadruped_flip_policy::Action action_scale{};
            for (std::size_t i = 0U; i < kMotorCount; ++i) {
                default_position[i] = static_cast<float>(config_.default_joint_position[i]);
                action_scale[i] = static_cast<float>(config_.action_scale[i]);
            }
            flip_policy_.loadDirectory(config_.flip_policy_dir,
                                       config_.flip_policy_config_path,
                                       config_.policy_backend,
                                       default_position, action_scale,
                                       static_cast<float>(config_.flip_torque_limit_nm),
                                       &flip_warnings);
            for (const auto& warning : flip_warnings) {
                RCLCPP_WARN(rclcpp::get_logger("quadruped_deploy"), "[Flip] %s", warning.c_str());
            }
            if (flip_policy_.available(quadruped_flip_policy::FlipDirection::BACK) ||
                flip_policy_.available(quadruped_flip_policy::FlipDirection::FRONT) ||
                flip_policy_.available(quadruped_flip_policy::FlipDirection::LEFT) ||
                flip_policy_.available(quadruped_flip_policy::FlipDirection::RIGHT)) {
                flip_policy_ready_.store(true);
                startFlipLogging();
                RCLCPP_INFO(rclcpp::get_logger("quadruped_deploy"),
                            "[Flip] available tracking policies loaded from %s", config_.flip_policy_dir.c_str());
            }
        }

        quadruped_fsm::StateMachineConfig fsm_config{};
        fsm_config.require_healthy_imu_for_enable =
            config_.require_healthy_imu_for_enable;
        fsm_config.require_fresh_joystick_for_enable =
            config_.use_joystick_command;
        fsm_config.sit_on_joystick_loss = config_.use_joystick_command;
        fsm_ = quadruped_fsm::ControlStateMachine(fsm_config);
        command_limits_ = config_.commandLimits();

        quadruped_fsm::JoystickConfig joystick_config{};
        joystick_config.handstand_enabled = config_.handstand_enabled;
        joystick_config.inverted_enabled = config_.inverted_enabled;
        joystick_config.deadzone = config_.joy_deadzone;
        joystick_config.vel_x_limit = config_.joy_vel_x_limit;
        joystick_config.vel_y_limit = config_.joy_vel_y_limit;
        joystick_config.ang_limit = config_.joy_ang_limit;
        joystick_config.invert_vel_x = config_.joy_invert_vel_x;
        joystick_config.invert_vel_y = config_.joy_invert_vel_y;
        joystick_config.invert_ang = config_.joy_invert_ang;
        joystick_ = quadruped_fsm::JoystickInterpreter(joystick_config);
        joystick_.setVelocityLimits(policy_profile_.vel_x_min, policy_profile_.vel_x_max,
                                    policy_profile_.vel_y_min, policy_profile_.vel_y_max,
                                    policy_profile_.ang_min, policy_profile_.ang_max);

        quadruped_policy::JointArray policy_default{};
        for (std::size_t i = 0U; i < kMotorCount; ++i) {
            policy_default[i] = static_cast<float>(config_.default_angles[i]);
        }
        observation_builder_ = quadruped_policy::ObservationBuilder(
            policy_profile_.phase_period_seconds,
            policy_profile_.moving_command_threshold, policy_default,
            policy_profile_.phase_always_active);
        roll_observation_builder_ = quadruped_policy::ObservationBuilder(
            roll_policy_profile_.phase_period_seconds,
            roll_policy_profile_.moving_command_threshold, policy_default,
            roll_policy_profile_.phase_always_active);
        get_up_observation_builder_ = quadruped_policy::ObservationBuilder(
            get_up_policy_profile_.phase_period_seconds,
            get_up_policy_profile_.moving_command_threshold, policy_default,
            get_up_policy_profile_.phase_always_active);
        inverted_observation_builder_ = quadruped_policy::ObservationBuilder(
            inverted_policy_profile_.phase_period_seconds,
            inverted_policy_profile_.moving_command_threshold, policy_default,
            inverted_policy_profile_.phase_always_active);
        if (config_.handstand_enabled) {
            handstand_observation_builder_ = quadruped_policy::ObservationBuilder(
                handstand_policy_profile_.phase_period_seconds,
                handstand_policy_profile_.moving_command_threshold,
                handstand_policy_profile_.default_joint_position,
                handstand_policy_profile_.phase_always_active);
            handstand_policy_history_ = quadruped_policy::PostureObservationHistory(
                handstand_policy_profile_.history_length);
        }
        policy_history_ = quadruped_policy::ObservationHistory(
            policy_profile_.history_length);
        roll_policy_history_ = quadruped_policy::ObservationHistory(
            roll_policy_profile_.history_length);
        get_up_policy_history_ = quadruped_policy::ObservationHistory(
            get_up_policy_profile_.history_length);
        inverted_policy_history_ = quadruped_policy::PostureObservationHistory(
            inverted_policy_profile_.history_length);

        SafetyMonitorConfig safety_config{};
        safety_config.imu_timeout_seconds = config_.imu_timeout;
        safety_monitor_ = SafetyMonitor(safety_config);

        backend_ = std::make_shared<RobotBackend>(config_.backendConfig(), nh_);
        RCLCPP_INFO(rclcpp::get_logger("quadruped_deploy"), "[Deploy] creating livelybot_serial::robot ...");
        std::string backend_error;
        if (!backend_->initialize(&backend_error)) {
            RCLCPP_ERROR(rclcpp::get_logger("quadruped_deploy"), "[Deploy] %s", backend_error.c_str());
            backend_.reset();
            return false;
        }
        RCLCPP_INFO(rclcpp::get_logger("quadruped_deploy"), "[Deploy] %zu motors ready", backend_->motorCount());
        if (!backend_->stopAndFlush(config_.stop_repetitions)) {
            RCLCPP_ERROR(rclcpp::get_logger("quadruped_deploy"), "[Deploy] initial stop_and_flush failed; refusing to start control");
            backend_.reset();
            return false;
        }
        logStartupMotorConnections();

        RCLCPP_INFO(rclcpp::get_logger("quadruped_deploy"), "[Safety] actuation gate=%s (motor=%s feedback_mode=%s); "
                 "RL gate=%s (%s_runtime=%s)",
                 config_.actuationPermitted() ? "OPEN" : "CLOSED",
                 config_.motor_protection_enabled ? "verified" : "disabled",
                 config_.feedback_mode_verified ? "verified" : "unverified",
                 config_.rlPermitted() ? "OPEN" : "CLOSED",
                 config_.policy_backend.c_str(),
                 (config_.policy_backend == "cpu"
                      ? config_.cpu_runtime_verified
                      : config_.board_runtime_verified)
                     ? "verified"
                     : "unverified");
        if (config_.reference_project_compatibility) {
            RCLCPP_WARN(rclcpp::get_logger("quadruped_deploy"), "[Safety] reference-project compatibility enabled; "
                     "feedback-mode, policy-runtime and policy-rate verification gates are bypassed");
        }
        if (config_.vision_policy_enabled) {
            quadruped_policy::JointArray default_position{};
            quadruped_policy::Action action_scale{};
            for (std::size_t joint = 0U; joint < kMotorCount; ++joint) {
                default_position[joint] =
                    static_cast<float>(config_.default_angles[joint]);
                action_scale[joint] =
                    static_cast<float>(config_.action_scale[joint]);
            }
            if (!vision_policy_.load(
                    config_.vision_policy_model_path,
                    config_.vision_policy_metadata_path,
                    config_.vision_policy_backend,
                    config_.vision_policy_source_robot, config_.joint_names,
                    default_position, action_scale, &policy_error)) {
                RCLCPP_ERROR(rclcpp::get_logger("quadruped_deploy"),
                             "[Vision] policy rejected: %s",
                             policy_error.c_str());
                return false;
            }
            policy_ready_.store(true);
            RCLCPP_INFO(rclcpp::get_logger("quadruped_deploy"),
                        "[Vision] policy loaded on %s: %s (depth=%s)",
                        config_.vision_policy_backend == "gpu"
                            ? "ONNX CUDA GPU" : "RKNN NPU",
                        config_.vision_policy_model_path.c_str(),
                        config_.vision_depth_topic.c_str());
        } else {
            policy_ = quadruped_policy::RknnPolicyRunner(
                quadruped_policy::makePolicyBackend(config_.policy_backend));
            if (policy_.load(config_.policy_model_path, policy_profile_, &policy_error)) {
                policy_ready_.store(true);
                RCLCPP_INFO(rclcpp::get_logger("quadruped_deploy"),
                         "[Deploy] policy '%s' backend '%s' loaded: %s",
                         config_.policy_name.c_str(),
                         policy_.backendName(),
                         config_.policy_model_path.c_str());
            } else {
                policy_ready_.store(false);
                RCLCPP_WARN(rclcpp::get_logger("quadruped_deploy"), "[Deploy] policy unavailable (%s); node will remain "
                         "usable outside RL", policy_error.c_str());
            }
        }

        roll_left_policy_ = quadruped_policy::RknnPolicyRunner(
            quadruped_policy::makePolicyBackend(config_.policy_backend));
        if (roll_left_policy_.load(config_.roll_left_policy_model_path,
                                   roll_policy_profile_, &policy_error)) {
            roll_left_policy_ready_.store(true);
            RCLCPP_INFO(rclcpp::get_logger("quadruped_deploy"),
                        "[Deploy] left roll policy loaded (%zu dims, %.2f s): %s",
                        roll_policy_profile_.single_observation_size * roll_policy_profile_.history_length,
                        static_cast<double>(roll_policy_profile_.phase_period_seconds),
                        config_.roll_left_policy_model_path.c_str());
        } else {
            roll_left_policy_ready_.store(false);
            RCLCPP_ERROR(rclcpp::get_logger("quadruped_deploy"),
                         "[Deploy] left roll policy rejected: %s", policy_error.c_str());
            return false;
        }
        roll_right_policy_ = quadruped_policy::RknnPolicyRunner(
            quadruped_policy::makePolicyBackend(config_.policy_backend));
        if (roll_right_policy_.load(config_.roll_right_policy_model_path,
                                    roll_policy_profile_, &policy_error)) {
            roll_right_policy_ready_.store(true);
            RCLCPP_INFO(rclcpp::get_logger("quadruped_deploy"),
                        "[Deploy] right roll policy loaded (%zu dims, %.2f s): %s",
                        roll_policy_profile_.single_observation_size * roll_policy_profile_.history_length,
                        static_cast<double>(roll_policy_profile_.phase_period_seconds),
                        config_.roll_right_policy_model_path.c_str());
        } else {
            roll_right_policy_ready_.store(false);
            RCLCPP_ERROR(rclcpp::get_logger("quadruped_deploy"),
                         "[Deploy] right roll policy rejected: %s", policy_error.c_str());
            return false;
        }

        get_up_policy_ = quadruped_policy::RknnPolicyRunner(quadruped_policy::makePolicyBackend(config_.policy_backend));
        if (get_up_policy_.load(config_.get_up_policy_model_path, get_up_policy_profile_, &policy_error)) {
            get_up_policy_ready_.store(true);
            RCLCPP_INFO(rclcpp::get_logger("quadruped_deploy"), "[Deploy] get-up policy '%s' loaded: %s", config_.get_up_policy_name.c_str(), config_.get_up_policy_model_path.c_str());
        } else {
            get_up_policy_ready_.store(false);
            RCLCPP_WARN(rclcpp::get_logger("quadruped_deploy"), "[Deploy] get-up policy unavailable: %s", policy_error.c_str());
        }

        inverted_policy_ = quadruped_policy::RknnPolicyRunner(
            quadruped_policy::makePolicyBackend(config_.policy_backend));
        if (inverted_policy_.load(config_.inverted_policy_model_path, inverted_policy_profile_, &policy_error)) {
            inverted_policy_ready_.store(true);
            RCLCPP_INFO(rclcpp::get_logger("quadruped_deploy"),
                        "[Deploy] inverted policy '%s' loaded (5 x 48 at 50 Hz): %s",
                        config_.inverted_policy_name.c_str(), config_.inverted_policy_model_path.c_str());
        } else {
            inverted_policy_ready_.store(false);
            RCLCPP_WARN(rclcpp::get_logger("quadruped_deploy"), "[Deploy] inverted policy unavailable: %s", policy_error.c_str());
        }

        // 未加载策略时没有观测可记录，创建空文件只会干扰日志目录。
        if (policy_ready_.load() && !config_.vision_policy_enabled) {
            startObsLogging();
        } else if (config_.vision_policy_enabled) {
            RCLCPP_INFO(rclcpp::get_logger("quadruped_deploy"),
                        "[ObsLog] legacy locomotion log is disabled for the visual policy contract");
        } else {
            RCLCPP_WARN(rclcpp::get_logger("quadruped_deploy"), "[ObsLog] no policy loaded; observation log not started");
        }

        JointArray initial_position{};
        JointArray initial_velocity{};
        JointFeedbackInfo initial_feedback{};
        if (backend_->readJointState(initial_position, initial_velocity,
                                     &backend_error, &initial_feedback)) {
            setJointState(initial_position, initial_velocity, initial_feedback);
            hold_target_ = initial_position;
        } else {
            // robot 构造函数异步启动反馈采集；配置的启动宽限期内允许继续初始化。
            RCLCPP_WARN(rclcpp::get_logger("quadruped_deploy"), "[Deploy] initial feedback unavailable: %s",
                     backend_error.c_str());
            hold_target_ = config_.sit_angles;
        }
        target_ = hold_target_;

        imu_updated_at_.store(0.0);
        motor_comm_healthy_.store(false);
        imu_healthy_.store(false);
        joystick_fresh_.store(!config_.use_joystick_command);
        joystick_updated_at_.store(0.0);
        state_generation_.store(packState(fsm_.state(), fsm_.generation()));
        initialized_at_ = quadruped_common::system_now();

        sub_imu_ = nh_->create_subscription<sensor_msgs::msg::Imu>("/imu/data", rclcpp::SensorDataQoS().keep_last(1), std::bind(&DeployNode::onImu, this, std::placeholders::_1));
        if (config_.vision_policy_enabled) {
            sub_depth_ = nh_->create_subscription<sensor_msgs::msg::Image>(
                config_.vision_depth_topic, rclcpp::SensorDataQoS().keep_last(2),
                std::bind(&DeployNode::onDepth, this, std::placeholders::_1));
        }
        // 保留短按的按下与松开帧，避免小队列覆盖模式切换边沿。
        sub_joy_ = nh_->create_subscription<sim2real_msg::msg::Joy>("/joy_msg", rclcpp::QoS(32).reliable(), std::bind(&DeployNode::onJoy, this, std::placeholders::_1));
        sub_cmd_ = nh_->create_subscription<geometry_msgs::msg::Twist>("/cmd_vel", 5, std::bind(&DeployNode::onCmdVel, this, std::placeholders::_1));
        pub_state_ = nh_->create_publisher<sensor_msgs::msg::JointState>("qd_motor_state", 10);
        pub_target_ = nh_->create_publisher<sensor_msgs::msg::JointState>("qd_motor_target", 10);
        return true;
    }

    void start()
    {
        if (running_.exchange(true)) {
            return;
        }
        pd_thread_ = std::thread(&DeployNode::pdLoop, this);
        rl_thread_ = std::thread(&DeployNode::rlLoop, this);
        flip_thread_ = std::thread(&DeployNode::flipLoop, this);
        monitor_thread_ = std::thread(&DeployNode::motorMonitorLoop, this);
        log_thread_ = std::thread(&DeployNode::logLoop, this);
        RCLCPP_INFO(rclcpp::get_logger("quadruped_deploy"), "[Deploy] started in %s; policy_ready=%s",
                 quadruped_fsm::controlStateName(fsm_.state()),
                 policy_ready_.load() ? "true" : "false");
    }

    void stop()
    {
        const bool was_running = running_.exchange(false);
        if (was_running) {
            if (pd_thread_.joinable()) {
                pd_thread_.join();
            }
            if (rl_thread_.joinable()) {
                rl_thread_.join();
            }
            if (flip_thread_.joinable()) {
                flip_thread_.join();
            }
            if (monitor_thread_.joinable()) {
                monitor_thread_.join();
            }
            if (log_thread_.joinable()) {
                log_thread_.join();
            }
        }
        // 先让所有控制线程退出，再执行最终停机；否则 PD/反馈线程可能持有硬件 I/O 锁，
        // 与这里的 stop_and_flush 互相等待，导致 Ctrl-C 无法完成退出。
        if (backend_ != nullptr && !stopHardwareNow()) {
            RCLCPP_ERROR(rclcpp::get_logger("quadruped_deploy"), "[Deploy] final stop_and_flush failed");
        }
        // 策略线程已经停止，不会再产生新记录。
        if (obs_recorder_.started()) {
            obs_recorder_.stop();
            const ObsRecorder::Stats stats = obs_recorder_.stats();
            RCLCPP_INFO(rclcpp::get_logger("quadruped_deploy"), "[ObsLog] recorded %llu observations (%llu dropped, "
                     "%llu write errors) to %s",
                     static_cast<unsigned long long>(stats.written),
                     static_cast<unsigned long long>(stats.dropped),
                     static_cast<unsigned long long>(stats.write_failures),
                     obs_recorder_.path().c_str());
        }
        stopFlipLogging();
    }

private:
    void logStartupMotorConnections()
    {
        constexpr double kStartupCheckTimeoutSeconds = 1.5;
        const auto deadline = std::chrono::steady_clock::now() +
                              std::chrono::duration<double>(
                                  kStartupCheckTimeoutSeconds);
        std::vector<MotorConnectionStatus> statuses;
        std::size_t connected_count = 0U;
        bool snapshot_available = false;

        RCLCPP_INFO(rclcpp::get_logger("quadruped_deploy"), "[Startup][Motor] checking feedback from %zu configured motors "
                 "(timeout %.1fs)",
                 backend_->motorCount(), kStartupCheckTimeoutSeconds);
        while (rclcpp::ok() && std::chrono::steady_clock::now() < deadline) {
            std::string error;
            if (backend_->readMotorConnectionStatus(
                    quadruped_common::system_now().seconds(), config_.motor_feedback_timeout,
                    statuses, &error)) {
                snapshot_available = true;
                connected_count = 0U;
                for (const MotorConnectionStatus& status : statuses) {
                    if (status.connected) {
                        ++connected_count;
                    }
                }
                if (connected_count == statuses.size() && !statuses.empty()) {
                    break;
                }
            } else if (!error.empty()) {
                RCLCPP_WARN_THROTTLE(rclcpp::get_logger("quadruped_deploy"), quadruped_common::steady_clock(), 500, "[Startup][Motor] feedback snapshot unavailable: %s",
                                  error.c_str());
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(50));
        }

        if (!snapshot_available || statuses.empty()) {
            RCLCPP_ERROR(rclcpp::get_logger("quadruped_deploy"), "[Startup][Motor] unable to read the configured motor "
                      "feedback snapshot; connection cannot be confirmed");
            return;
        }

        RCLCPP_INFO(rclcpp::get_logger("quadruped_deploy"), "[Startup][Motor] feedback connection: %zu/%zu motors responding",
                 connected_count, statuses.size());
        for (const MotorConnectionStatus& status : statuses) {
            std::ostringstream line;
            line << "[Startup][Motor] "
                 << (status.connected ? "[OK]      " : "[MISSING] ")
                 << "index=" << status.index
                 << " name=" << (status.name.empty() ? "<unnamed>" : status.name)
                 << " board=" << status.canboard
                 << " port=" << status.canport
                 << " id=" << status.id
                 << " mode=0x" << std::hex << std::uppercase
                 << static_cast<unsigned int>(status.mode)
                 << " fault=0x" << static_cast<unsigned int>(status.fault)
                 << std::dec;
            if (status.feedback_received &&
                std::isfinite(status.feedback_age_seconds)) {
                line << std::fixed << std::setprecision(1)
                     << " age_ms=" << status.feedback_age_seconds * 1000.0;
            } else {
                line << " age_ms=n/a";
            }
            if (status.connected) {
                RCLCPP_INFO(rclcpp::get_logger("quadruped_deploy"), "%s", line.str().c_str());
            } else {
                RCLCPP_WARN(rclcpp::get_logger("quadruped_deploy"), "%s", line.str().c_str());
            }
        }
        if (connected_count != statuses.size()) {
            RCLCPP_WARN(rclcpp::get_logger("quadruped_deploy"), "[Startup][Motor] %zu motor(s) did not answer the startup "
                     "feedback query; powered enable remains blocked until "
                     "the safety monitor sees all feedback as healthy",
                     statuses.size() - connected_count);
        } else {
            RCLCPP_INFO(rclcpp::get_logger("quadruped_deploy"), "[Startup][Motor] all configured motors answered; this "
                     "confirms communication only, not fault-free operation");
        }
    }

    quadruped_fsm::FsmInput fsmInput() noexcept
    {
        quadruped_fsm::FsmInput input{};
        input.motor_feedback_healthy = motor_comm_healthy_.load();
        input.imu_healthy = imu_healthy_.load();
        input.interpolation_finished = false;
        input.joystick_fresh = joystick_fresh_.load();
        input.actuation_permitted = config_.actuationPermitted();
        const quadruped_fsm::VelocityCommand locomotion_command = currentCommand();
        input.locomotion_requested =
            std::hypot(locomotion_command.vel_x, locomotion_command.vel_y) +
                std::abs(locomotion_command.ang) >
            static_cast<double>(policy_profile_.moving_command_threshold);
        bool vision_depth_fresh = true;
        if (config_.vision_policy_enabled) {
            quadruped_policy::VisionDepthInput depth{};
            vision_depth_fresh = vision_depth_ready_.load() &&
                depth_preprocessor_.sample(monotonicSeconds(),
                    config_.vision_depth_timeout, depth, nullptr, nullptr);
            if (!vision_depth_fresh) {
                vision_depth_ready_.store(false);
            }
        }
        input.trot_permitted = policy_ready_.load() && config_.rlPermitted() &&
            vision_depth_fresh;
        input.roll_left_permitted = roll_left_policy_ready_.load() && config_.rollPermitted();
        input.roll_right_permitted = roll_right_policy_ready_.load() && config_.rollPermitted();
        input.get_up_permitted = get_up_policy_ready_.load() && config_.rlPermitted();
        input.handstand_permitted = config_.handstand_enabled && config_.rlPermitted();
        input.inverted_permitted = config_.inverted_enabled && inverted_policy_ready_.load() && config_.rlPermitted();
        const double now = monotonicSeconds();
        std::array<double, 3> gravity{};
        std::array<double, 3> angular_velocity{};
        double imu_received_at;
        {
            std::lock_guard<std::mutex> lock(imu_mutex_);
            gravity = projected_gravity_;
            angular_velocity = angular_velocity_;
            imu_received_at = imu_received_monotonic_seconds_;
        }
        const double angular_speed = std::hypot(std::hypot(angular_velocity[0], angular_velocity[1]), angular_velocity[2]);
        const bool fallen_candidate = gravity[2] >= config_.get_up_fallen_gravity_z_threshold;
        const bool upright_candidate = gravity[2] <= config_.get_up_upright_gravity_z_threshold &&
            angular_speed <= config_.get_up_angular_speed_threshold;
        if (fallen_candidate) {
            if (fallen_since_ == 0.0) fallen_since_ = now;
        } else {
            fallen_since_ = 0.0;
        }
        if (upright_candidate) {
            if (upright_since_ == 0.0) upright_since_ = now;
        } else {
            upright_since_ = 0.0;
        }
        input.robot_fallen = input.imu_healthy && fallen_since_ > 0.0 &&
            now - fallen_since_ >= config_.get_up_fallen_confirm_seconds;
        input.robot_upright = input.imu_healthy && upright_since_ > 0.0 &&
            now - upright_since_ >= config_.get_up_upright_confirm_seconds;
        bool entry_candidate = (input.handstand_permitted || input.inverted_permitted ||
            input.roll_left_permitted || input.roll_right_permitted) && input.motor_feedback_healthy &&
            input.imu_healthy && input.joystick_fresh && gravity[2] <= -0.94 &&
            angular_speed <= 0.5 && now - imu_received_at <= config_.imu_timeout;
        if (entry_candidate) {
            {
                std::lock_guard<std::mutex> lock(command_mutex_);
                entry_candidate = joystick_neutral_ &&
                    std::max({std::abs(joystick_command_.vel_x), std::abs(joystick_command_.vel_y),
                              std::abs(joystick_command_.ang)}) <= 0.05;
            }
            std::lock_guard<std::mutex> lock(joint_mutex_);
            for (std::size_t joint = 0; joint < kMotorCount && entry_candidate; ++joint) {
                entry_candidate = now - joint_feedback_info_.received_monotonic_seconds[joint] <=
                    config_.motor_feedback_timeout && std::abs(joint_velocity_[joint]) <= 1.0 &&
                    std::abs(joint_position_[joint] - config_.default_angles[joint]) <= 0.30;
            }
        }
        if (entry_candidate) {
            if (handstand_entry_since_ == 0.0) handstand_entry_since_ = now;
        } else {
            handstand_entry_since_ = 0.0;
        }
        input.handstand_entry_ready = entry_candidate && now - handstand_entry_since_ >= 0.5;
        input.inverted_entry_ready = input.handstand_entry_ready;
        const bool roll_entry_stable = input.handstand_entry_ready;
        input.roll_start_permitted = false;
        input.monotonic_seconds = now;
        const auto active_state = state();
        input.flip_permitted = flip_policy_ready_.load() && config_.rlPermitted();
        double roll_send_deadline = 0.0;
        if (active_state == ControlState::FLIP_ACTIVE) {
            std::lock_guard<std::mutex> io_lock(hardware_io_mutex_);
            input.flip_final_sent_at = tracking_final_sent_at_;
            input.flip_execution_expired = tracking_final_sent_at_ == 0.0 && now >= tracking_send_deadline_;
        }
        if (active_state == ControlState::ROLL_LEFT_ACTIVE ||
            active_state == ControlState::ROLL_RIGHT_ACTIVE) {
            std::lock_guard<std::mutex> io_lock(hardware_io_mutex_);
            input.roll_final_sent_at = roll_final_sent_at_;
            roll_send_deadline = roll_send_deadline_;
        }
        if (input.motor_feedback_healthy && input.imu_healthy &&
            (active_state == ControlState::STAND_HOLD || active_state == ControlState::STANDING_UP ||
             active_state == ControlState::FLIP_ACTIVE || active_state == ControlState::RL_ACTIVE ||
             active_state == ControlState::HANDSTAND_ACTIVE ||
             active_state == ControlState::INVERTED_ACTIVE ||
             active_state == ControlState::ROLL_LEFT_ACTIVE ||
             active_state == ControlState::ROLL_RIGHT_ACTIVE)) {
            ObservationSynchronizer::Frame feedback{};
            const double max_age = std::min({config_.motor_feedback_timeout, config_.imu_timeout, 0.10});
            if (observation_sync_.sample(now, 0.0, max_age, feedback)) {
                const double synchronized_angular_speed = std::hypot(
                    std::hypot(feedback.angular_velocity[0], feedback.angular_velocity[1]),
                    feedback.angular_velocity[2]);
                double max_pose_error = 0.0;
                double max_joint_speed = 0.0;
                for (std::size_t joint = 0; joint < kMotorCount; ++joint) {
                    max_pose_error = std::max(max_pose_error,
                        std::abs(feedback.position[joint] - config_.default_angles[joint]));
                    max_joint_speed = std::max(max_joint_speed, std::abs(feedback.velocity[joint]));
                }
                if (feedback.projected_gravity[2] <= -0.94 &&
                    synchronized_angular_speed <= 1.0) {
                    input.flip_pose_safe = true;
                    std::lock_guard<std::mutex> lock(command_mutex_);
                    const bool neutral = joystick_neutral_ &&
                        std::max({std::abs(joystick_command_.vel_x),
                                  std::abs(joystick_command_.vel_y),
                                  std::abs(joystick_command_.ang)}) <= 0.05;
                    input.flip_prepare_permitted = neutral && max_joint_speed <= 1.0;
                    input.flip_start_permitted = input.flip_prepare_permitted &&
                        max_pose_error <= 0.20;
                    input.roll_start_permitted = roll_entry_stable &&
                        neutral && max_joint_speed <= 1.0 && max_pose_error <= 0.20;
                }
            }
        }
        if (active_state == ControlState::ROLL_LEFT_ACTIVE ||
            active_state == ControlState::ROLL_RIGHT_ACTIVE) {
            input.roll_execution_expired = input.roll_final_sent_at <= 0.0 &&
                now >= roll_send_deadline;
        }
        return input;
    }

    quadruped_fsm::ControlState state() const noexcept
    {
        return unpackState(state_generation_.load());
    }

    void dispatchEvent(const quadruped_fsm::ControlEvent event)
    {
        std::lock_guard<std::mutex> transition_lock(transition_mutex_);
        const ControlState current_state = state();
        const bool posture_exit_request =
            (current_state == ControlState::HANDSTAND_ACTIVE &&
             event == quadruped_fsm::ControlEvent::HANDSTAND_TOGGLE) ||
            (current_state == ControlState::INVERTED_ACTIVE &&
             event == quadruped_fsm::ControlEvent::INVERTED_TOGGLE);
        if (posture_exit_request) {
            if (posture_return_requested_.exchange(true)) {
                RCLCPP_WARN(rclcpp::get_logger("quadruped_deploy"),
                            "[FSM] posture return is already running");
                return;
            }
            posture_return_generation_.store(
                unpackGeneration(state_generation_.load()));
            posture_return_completed_steps_.store(0U);
            RCLCPP_INFO(rclcpp::get_logger("quadruped_deploy"),
                        "[FSM] %s return requested; running the policy return phase",
                        quadruped_fsm::controlStateName(current_state));
            return;
        }
        const bool flip_event = event == quadruped_fsm::ControlEvent::FRONT_FLIP_REQUEST ||
            event == quadruped_fsm::ControlEvent::LEFT_FLIP_REQUEST ||
            event == quadruped_fsm::ControlEvent::RIGHT_FLIP_REQUEST ||
            event == quadruped_fsm::ControlEvent::BACK_FLIP_REQUEST;
        if (flip_event) {
            const auto direction = policyDirection(event);
            if (direction == quadruped_flip_policy::FlipDirection::FRONT && !front_flip_enabled_) {
                RCLCPP_WARN(rclcpp::get_logger("quadruped_deploy"), "[Flip] front flip is disabled");
                return;
            }
            const auto* runner = flip_policy_.runner(direction);
            if (runner == nullptr) {
                RCLCPP_WARN(rclcpp::get_logger("quadruped_deploy"),
                            "[Flip] requested direction policy is unavailable");
                return;
            }
            const bool runtime_verified = runner->usesOnnx()
                ? config_.cpu_runtime_verified : config_.board_runtime_verified;
            if (!config_.rlPermitted() ||
                (!config_.reference_project_compatibility && !runtime_verified)) {
                RCLCPP_WARN(rclcpp::get_logger("quadruped_deploy"), "[Flip] tracking runtime is not permitted");
                return;
            }
        }
        const bool powered_event =
            event == quadruped_fsm::ControlEvent::START_REQUEST ||
            event == quadruped_fsm::ControlEvent::RB_REQUEST ||
            event == quadruped_fsm::ControlEvent::LB_REQUEST ||
            event == quadruped_fsm::ControlEvent::INVERTED_TOGGLE ||
            event == quadruped_fsm::ControlEvent::HANDSTAND_TOGGLE;
        if (powered_event && !config_.actuationPermitted()) {
            RCLCPP_ERROR_THROTTLE(rclcpp::get_logger("quadruped_deploy"), quadruped_common::steady_clock(), 1000, "[FSM] %s rejected: hardware actuation verification "
                     "gate is closed",
                quadruped_fsm::controlEventName(event));
        }
        const bool entering_rl = event == quadruped_fsm::ControlEvent::START_REQUEST &&
            state() == quadruped_fsm::ControlState::PRONE_DISABLED;
        if (entering_rl &&
            (!policy_ready_.load() || !config_.rlPermitted())) {
            RCLCPP_WARN_THROTTLE(rclcpp::get_logger("quadruped_deploy"), quadruped_common::steady_clock(), 1000,
                              "[FSM] RL request ignored: policy or runtime "
                              "verification gate is not ready");
            return;
        }

        quadruped_fsm::FsmOutput output{};
        {
            std::lock_guard<std::mutex> lock(fsm_mutex_);
            output = fsm_.handle(event, fsmInput());
        }
        if ((event == quadruped_fsm::ControlEvent::LB_REQUEST ||
             event == quadruped_fsm::ControlEvent::RB_REQUEST) &&
            !output.state_changed) {
            const auto input = fsmInput();
            RCLCPP_WARN(rclcpp::get_logger("quadruped_deploy"),
                        "[FSM] %s ignored in %s (trot=%s, left_roll=%s, right_roll=%s, start_ready=%s)",
                        quadruped_fsm::controlEventName(event),
                        quadruped_fsm::controlStateName(state()),
                        input.trot_permitted ? "true" : "false",
                        input.roll_left_permitted ? "true" : "false",
                        input.roll_right_permitted ? "true" : "false",
                        input.roll_start_permitted ? "true" : "false");
        }
        if (event == quadruped_fsm::ControlEvent::HANDSTAND_TOGGLE && !output.state_changed) {
            RCLCPP_WARN(rclcpp::get_logger("quadruped_deploy"),
                        "[FSM] handstand entry requires stable upright TROT, neutral controls and ready policies");
        }
        if (event == quadruped_fsm::ControlEvent::INVERTED_TOGGLE && !output.state_changed) {
            const auto input = fsmInput();
            RCLCPP_WARN(rclcpp::get_logger("quadruped_deploy"),
                        "[FSM] inverted toggle ignored in %s (enabled=%s, ready=%s, joystick_fresh=%s, permitted=%s)",
                        quadruped_fsm::controlStateName(state()),
                        config_.inverted_enabled ? "true" : "false",
                        input.inverted_permitted && inverted_policy_ready_.load() ? "true" : "false",
                        input.joystick_fresh ? "true" : "false",
                        input.actuation_permitted ? "true" : "false");
        }
        applyFsmOutput(output);
    }

    void completePostureReturn(const std::uint64_t expected_snapshot)
    {
        std::lock_guard<std::mutex> transition_lock(transition_mutex_);
        if (expected_snapshot != state_generation_.load() ||
            !posture_return_requested_.load()) {
            return;
        }
        const ControlState current_state = unpackState(expected_snapshot);
        const std::uint64_t generation = unpackGeneration(expected_snapshot);
        if (!isPostureState(current_state) ||
            generation != posture_return_generation_.load()) {
            posture_return_requested_.store(false);
            posture_return_completed_steps_.store(0U);
            return;
        }
        const quadruped_fsm::ControlEvent event =
            current_state == ControlState::HANDSTAND_ACTIVE
                ? quadruped_fsm::ControlEvent::HANDSTAND_TOGGLE
                : quadruped_fsm::ControlEvent::INVERTED_TOGGLE;
        quadruped_fsm::FsmOutput output{};
        {
            std::lock_guard<std::mutex> lock(fsm_mutex_);
            output = fsm_.handle(event, fsmInput());
        }
        posture_return_requested_.store(false);
        posture_return_completed_steps_.store(0U);
        if (!output.state_changed) {
            RCLCPP_ERROR(rclcpp::get_logger("quadruped_deploy"),
                         "[FSM] posture return completed but TROT transition was rejected");
            forceHardwareFault();
            return;
        }
        RCLCPP_INFO(rclcpp::get_logger("quadruped_deploy"),
                    "[FSM] posture return policy completed");
        applyFsmOutput(output);
    }

    static quadruped_flip_policy::FlipDirection policyDirection(
        const quadruped_fsm::ControlEvent event) noexcept
    {
        switch (event) {
            case quadruped_fsm::ControlEvent::FRONT_FLIP_REQUEST:
                return quadruped_flip_policy::FlipDirection::FRONT;
            case quadruped_fsm::ControlEvent::LEFT_FLIP_REQUEST:
                return quadruped_flip_policy::FlipDirection::LEFT;
            case quadruped_fsm::ControlEvent::RIGHT_FLIP_REQUEST:
                return quadruped_flip_policy::FlipDirection::RIGHT;
            default:
                return quadruped_flip_policy::FlipDirection::BACK;
        }
    }

    static quadruped_flip_policy::FlipDirection policyDirection(
        const quadruped_fsm::FlipMotion motion) noexcept
    {
        switch (motion) {
            case quadruped_fsm::FlipMotion::FRONT: return quadruped_flip_policy::FlipDirection::FRONT;
            case quadruped_fsm::FlipMotion::LEFT: return quadruped_flip_policy::FlipDirection::LEFT;
            case quadruped_fsm::FlipMotion::RIGHT: return quadruped_flip_policy::FlipDirection::RIGHT;
            default: return quadruped_flip_policy::FlipDirection::BACK;
        }
    }

    void advanceStateMachine(const std::uint64_t completed_trajectory = 0U)
    {
        std::lock_guard<std::mutex> transition_lock(transition_mutex_);
        if (completed_trajectory != 0U && completed_trajectory != state_generation_.load()) {
            return;
        }
        quadruped_fsm::FsmInput input = fsmInput();
        input.interpolation_finished = completed_trajectory != 0U;
        quadruped_fsm::FsmOutput output{};
        {
            std::lock_guard<std::mutex> lock(fsm_mutex_);
            output = fsm_.update(input);
        }
        if (output.state_changed || output.request_stop || output.start_pose_interpolation ||
            output.flip_motion_finished || output.flip_request_expired) {
            applyFsmOutput(output);
        }
    }

    void applyFsmOutput(const quadruped_fsm::FsmOutput& output)
    {
        const auto previous_state = state();
        const bool posture_policy_switch = output.state_changed && usesPolicy(previous_state) &&
            usesPolicy(output.state) &&
            (previous_state == ControlState::HANDSTAND_ACTIVE ||
             output.state == ControlState::HANDSTAND_ACTIVE ||
             previous_state == ControlState::INVERTED_ACTIVE ||
             output.state == ControlState::INVERTED_ACTIVE);
        const std::uint64_t snapshot = packState(output.state, output.generation);

        if (output.flip_motion_finished) {
            if (output.start_pose_interpolation) {
                RCLCPP_INFO(rclcpp::get_logger("quadruped_deploy"),
                            "[Flip] final action frame sent; interpolating to the default stand pose");
            } else if (output.state == ControlState::RL_ACTIVE) {
                RCLCPP_INFO(rclcpp::get_logger("quadruped_deploy"),
                            "[Flip] final action frame sent; returning to TROT for fall recovery");
            } else {
                RCLCPP_INFO(rclcpp::get_logger("quadruped_deploy"),
                            "[Flip] final action frame sent; entering the stop sequence");
            }
        }
        if (output.flip_request_expired) {
            RCLCPP_WARN(rclcpp::get_logger("quadruped_deploy"), "[Flip] queued request expired");
        }
        if (output.flip_fault_reason != nullptr) {
            RCLCPP_ERROR(rclcpp::get_logger("quadruped_deploy"), "[Flip] %s", output.flip_fault_reason);
        }

        if (output.request_stop) {
            publishState(snapshot);
            const bool stopped = stopHardwareNow();
            {
                std::lock_guard<std::mutex> lock(joystick_mutex_);
                joystick_.reset();
            }
            {
                std::lock_guard<std::mutex> lock(command_mutex_);
                joystick_command_ = quadruped_fsm::VelocityCommand{};
                joystick_neutral_ = false;
                external_command_ = quadruped_fsm::VelocityCommand{};
                joystick_command_updated_at_ = rclcpp::Time(0, 0, RCL_SYSTEM_TIME);
                external_command_updated_at_ = rclcpp::Time(0, 0, RCL_SYSTEM_TIME);
            }
            {
                std::lock_guard<std::mutex> lock(trajectory_mutex_);
                pose_interpolator_.cancel();
            }
            if (!stopped) {
                if (output.state != quadruped_fsm::ControlState::FAULT_STOP) {
                    RCLCPP_ERROR(rclcpp::get_logger("quadruped_deploy"), "[FSM] stop_and_flush was not confirmed; "
                              "latching FAULT_STOP");
                    // 调用者持有 transition_mutex_。通过非递归辅助函数升级为故障后立即返回，避免陈旧 PRONE_DISABLED 输出覆盖故障状态。
                    forceHardwareFault();
                    return;
                }
                RCLCPP_ERROR(rclcpp::get_logger("quadruped_deploy"), "[FSM] stop_and_flush remains unconfirmed while "
                          "FAULT_STOP is latched; remove power and restart "
                          "after inspection");
            }
        }

        if (output.start_pose_interpolation) {
            JointArray from{};
            {
                std::lock_guard<std::mutex> lock(joint_mutex_);
                from = joint_position_;
            }
            const JointArray destination =
                output.pose_target == quadruped_fsm::PoseTarget::STAND
                    ? config_.default_angles
                    : config_.sit_angles;
            const double duration =
                output.pose_target == quadruped_fsm::PoseTarget::STAND
                    ? config_.stand_duration *
                          (output.flip_motion_finished ? kFlipRecoveryDurationScale : 1.0)
                    : config_.sit_duration;
            bool started = false;
            {
                std::lock_guard<std::mutex> lock(trajectory_mutex_);
                started = pose_interpolator_.start(from, destination, duration);
                if (started) {
                    trajectory_started_at_ = quadruped_common::system_now();
                    trajectory_target_ = output.pose_target;
                    publishState(snapshot);
                }
            }
            if (!started) {
                RCLCPP_ERROR(rclcpp::get_logger("quadruped_deploy"), "[FSM] failed to start finite pose interpolation");
                forceHardwareFault();
                return;
            }
        } else if (!output.request_stop && output.state_changed) {
            if (previous_state == ControlState::STANDING_UP) {
                std::lock_guard<std::mutex> lock(trajectory_mutex_);
                pose_interpolator_.cancel();
            }
            std::unique_lock<std::mutex> target_lock(target_mutex_);
            std::unique_lock<std::mutex> io_lock(hardware_io_mutex_);
            if (posture_policy_switch &&
                (target_generation_ != unpackGeneration(state_generation_.load()) ||
                 monotonicSeconds() > policyTargetDeadline())) {
                io_lock.unlock();
                target_lock.unlock();
                RCLCPP_ERROR(rclcpp::get_logger("quadruped_deploy"),
                             "[Safety] posture policy switch rejected: no fresh joint target");
                forceHardwareFault();
                return;
            }
            if (output.flip_motion != quadruped_fsm::FlipMotion::NONE) {
                const auto direction = policyDirection(output.flip_motion);
                const auto* runner = flip_policy_.runner(direction);
                flip_policy_direction_.store(direction);
                tracking_last_frame_sent_at_ = monotonicSeconds();
                tracking_send_deadline_ = tracking_last_frame_sent_at_ + runner->referenceDurationSeconds() + 1.0;
                tracking_final_sent_at_ = 0.0;
                tracking_target_final_ = false;
                tracking_target_frame_ = tracking_sent_frame_ = -1;
                target_ = config_.default_angles;
                RCLCPP_INFO(rclcpp::get_logger("quadruped_deploy"), "[Flip] starting %s (%s)",
                            quadruped_fsm::flipMotionName(output.flip_motion),
                            runner->usesOnnx() ? "ONNX CPU" : "RKNN NPU");
            } else if (output.state == ControlState::ROLL_LEFT_ACTIVE ||
                       output.state == ControlState::ROLL_RIGHT_ACTIVE) {
                roll_send_deadline_ = monotonicSeconds() + kRollExecutionTimeoutSeconds;
                roll_final_sent_at_ = 0.0;
                roll_target_final_ = false;
                target_ = config_.default_angles;
                RCLCPP_INFO(rclcpp::get_logger("quadruped_deploy"),
                            "[Roll] starting %s (%s)",
                            output.state == ControlState::ROLL_LEFT_ACTIVE ? "left" : "right",
                            config_.policy_backend == "cpu" ? "ONNX CPU" : "RKNN NPU");
            } else if (output.state == ControlState::PRONE_ENABLED) {
                hold_target_ = config_.sit_angles;
                target_ = hold_target_;
            } else if (!posture_policy_switch &&
                       (usesPolicy(output.state) || output.state == ControlState::STAND_HOLD ||
                        output.reset_policy_context)) {
                target_ = config_.default_angles;
            }
            target_generation_ = output.generation;
            if (posture_policy_switch || !usesPolicy(previous_state) ||
                previous_state == ControlState::ROLL_LEFT_ACTIVE ||
                previous_state == ControlState::ROLL_RIGHT_ACTIVE ||
                output.state == ControlState::ROLL_LEFT_ACTIVE ||
                output.state == ControlState::ROLL_RIGHT_ACTIVE) {
                target_updated_at_ = monotonicSeconds();
            }
            state_generation_.store(snapshot);
        }

        if (output.state_changed) {
            if (!isPostureState(output.state)) {
                posture_return_requested_.store(false);
                posture_return_completed_steps_.store(0U);
            }
            RCLCPP_INFO(rclcpp::get_logger("quadruped_deploy"), "[FSM] -> %s (generation=%llu)",
                     quadruped_fsm::controlStateName(output.state),
                     static_cast<unsigned long long>(output.generation));
        }
    }

    void publishState(const std::uint64_t snapshot)
    {
        std::lock_guard<std::mutex> io_lock(hardware_io_mutex_);
        state_generation_.store(snapshot);
    }

    double policyTargetDeadline() const noexcept
    {
        return target_updated_at_ + std::min(config_.motor_feedback_timeout, config_.imu_timeout);
    }

    void resetPolicyHistory(const std::uint64_t generation) noexcept
    {
        policy_history_.clear();
        vision_policy_history_.clear();
        vision_policy_.reset();
        roll_policy_history_.clear();
        get_up_policy_history_.clear();
        inverted_policy_history_.clear();
        handstand_policy_history_.clear();
        posture_return_requested_.store(false);
        posture_return_completed_steps_.store(0U);
        last_action_.fill(0.0F);
        policy_elapsed_seconds_ = 0.0;
        policy_context_generation_ = generation;
    }

    // dispatchEvent 和 advanceStateMachine 应用输出时持有 transition_mutex_。此辅助函数只处理应用过程中发现的不变量失效，因此不得递归获取同一切换锁。
    void forceHardwareFault()
    {
        quadruped_fsm::FsmOutput output{};
        {
            std::lock_guard<std::mutex> lock(fsm_mutex_);
            output = fsm_.handle(quadruped_fsm::ControlEvent::HARDWARE_FAULT,
                                 fsmInput());
        }
        applyFsmOutput(output);
    }

    static bool buttonPressed(const float value, const double threshold) noexcept
    {
        return std::isfinite(static_cast<double>(value)) &&
               static_cast<double>(value) > threshold;
    }

    bool triggerPressed(const float value) const noexcept
    {
        if (!std::isfinite(static_cast<double>(value))) {
            return false;
        }
        return config_.trigger_pressed_when_negative
                   ? static_cast<double>(value) < -config_.trigger_threshold
                   : static_cast<double>(value) > config_.trigger_threshold;
    }

    quadruped_fsm::JoystickSnapshot joystickSnapshot(
        const sim2real_msg::msg::Joy::ConstSharedPtr& message) const noexcept
    {
        quadruped_fsm::JoystickSnapshot snapshot{};
        snapshot.lt_pressed = triggerPressed(message->lt);
        snapshot.rt_pressed = triggerPressed(message->rt);
        snapshot.start_pressed = buttonPressed(message->start, config_.button_threshold);
        snapshot.back_pressed = buttonPressed(message->back, config_.button_threshold);
        snapshot.lb_pressed = buttonPressed(message->lb, config_.button_threshold);
        snapshot.rb_pressed = buttonPressed(message->rb, config_.button_threshold);
        snapshot.a_pressed = buttonPressed(message->a, config_.button_threshold);
        snapshot.b_pressed = buttonPressed(message->b, config_.button_threshold);
        snapshot.x_pressed = buttonPressed(message->x, config_.button_threshold);
        snapshot.y_pressed = buttonPressed(message->y, config_.button_threshold);
        snapshot.center_pressed = buttonPressed(message->center, config_.button_threshold) ||
                                  buttonPressed(message->r, config_.button_threshold);
        snapshot.left_x = finiteOrZero(message->l_horizontal);
        snapshot.left_y = finiteOrZero(message->l_vertical);
        snapshot.right_x = finiteOrZero(message->r_horizontal);
        return snapshot;
    }

    static bool joystickMessageFinite(
        const sim2real_msg::msg::Joy::ConstSharedPtr& message) noexcept
    {
        return message != nullptr && std::isfinite(message->lt) &&
               std::isfinite(message->rt) && std::isfinite(message->start) &&
               std::isfinite(message->back) && std::isfinite(message->a) &&
               std::isfinite(message->lb) && std::isfinite(message->rb) &&
               std::isfinite(message->b) && std::isfinite(message->x) &&
               std::isfinite(message->y) && std::isfinite(message->center) &&
               std::isfinite(message->r) &&
               std::isfinite(message->l_horizontal) &&
               std::isfinite(message->l_vertical) &&
               std::isfinite(message->r_horizontal);
    }

    void onImu(const sensor_msgs::msg::Imu::ConstSharedPtr& message)
    {
        if (message == nullptr) {
            imu_healthy_.store(false);
            return;
        }
        if (!std::isfinite(message->orientation.w) ||
            !std::isfinite(message->orientation.x) ||
            !std::isfinite(message->orientation.y) ||
            !std::isfinite(message->orientation.z) ||
            !std::isfinite(message->angular_velocity.x) ||
            !std::isfinite(message->angular_velocity.y) ||
            !std::isfinite(message->angular_velocity.z)) {
            imu_healthy_.store(false);
            return;
        }
        const double qw = message->orientation.w;
        const double qx = message->orientation.x;
        const double qy = message->orientation.y;
        const double qz = message->orientation.z;
        const double norm = std::sqrt(qw * qw + qx * qx + qy * qy + qz * qz);
        if (!std::isfinite(norm) || norm < 1.0e-6) {
            imu_healthy_.store(false);
            return;
        }
        const double inv_norm = 1.0 / norm;
        const double w = qw * inv_norm;
        const double x = qx * inv_norm;
        const double y = qy * inv_norm;
        const double z = qz * inv_norm;

        std::array<double, 3> angular_velocity{
            message->angular_velocity.x, message->angular_velocity.y,
            message->angular_velocity.z};
        std::array<double, 4> orientation{{w, x, y, z}};
        // rotate_inverse(q_wxyz, [0, 0, -1])，与训练任务使用的投影重力约定完全一致。
        std::array<double, 3> gravity{
            2.0 * (w * y - x * z),
            -2.0 * (y * z + w * x),
            -1.0 + 2.0 * (x * x + y * y)};
        {
            std::lock_guard<std::mutex> lock(imu_mutex_);
            angular_velocity_ = angular_velocity;
            projected_gravity_ = gravity;
            imu_received_monotonic_seconds_ = monotonicSeconds();
            imu_updated_at_.store(quadruped_common::system_now().seconds());
            observation_sync_.pushImu(imu_received_monotonic_seconds_,
                                      angular_velocity, gravity, orientation);
        }
    }

    void onDepth(const sensor_msgs::msg::Image::ConstSharedPtr& message)
    {
        if (message == nullptr) {
            vision_depth_ready_.store(false);
            return;
        }
        std::string error;
        if (!depth_preprocessor_.update(*message, monotonicSeconds(), &error)) {
            vision_depth_ready_.store(false);
            RCLCPP_WARN_THROTTLE(
                rclcpp::get_logger("quadruped_deploy"),
                quadruped_common::steady_clock(), 1000,
                "[Vision] rejected depth image: %s", error.c_str());
            return;
        }
        const bool was_ready = vision_depth_ready_.exchange(true);
        if (!was_ready) {
            RCLCPP_INFO(rclcpp::get_logger("quadruped_deploy"),
                        "[Vision] D435i depth stream is ready");
        }
    }

    void onCmdVel(const geometry_msgs::msg::Twist::ConstSharedPtr& message)
    {
        if (message == nullptr) {
            return;
        }
        const quadruped_fsm::VelocityCommand command = limitCommand({
            finiteOrZero(message->linear.x),
            finiteOrZero(message->linear.y),
            finiteOrZero(message->angular.z)});
        std::lock_guard<std::mutex> lock(command_mutex_);
        external_command_ = command;
        external_command_updated_at_ = quadruped_common::system_now();
    }

    void onJoy(const sim2real_msg::msg::Joy::ConstSharedPtr& message)
    {
        if (!joystickMessageFinite(message)) {
            if (message != nullptr &&
                (buttonPressed(message->center, config_.button_threshold) ||
                 buttonPressed(message->r, config_.button_threshold))) {
                dispatchEvent(quadruped_fsm::ControlEvent::EMERGENCY_STOP);
                return;
            }
            if (message != nullptr && buttonPressed(message->back, config_.button_threshold)) {
                dispatchEvent(quadruped_fsm::ControlEvent::NORMAL_STOP_REQUEST);
                return;
            }
            joystick_fresh_.store(false);
            dispatchEvent(quadruped_fsm::ControlEvent::NONE);
            return;
        }
        const quadruped_fsm::JoystickSnapshot snapshot = joystickSnapshot(message);
        quadruped_fsm::VelocityCommand command{};
        quadruped_fsm::ControlEvent event = quadruped_fsm::ControlEvent::NONE;
        // AsyncSpinner 可能在多个线程派发同一订阅的回调。解释器保存上升沿历史，因此读取和更新必须串行执行。
        {
            std::lock_guard<std::mutex> lock(joystick_mutex_);
            const double last = joystick_updated_at_.load();
            if (last > 0.0 && (!joystick_fresh_.load() ||
                quadruped_common::system_now().seconds() - last > config_.joystick_timeout)) {
                joystick_.synchronize(snapshot);
            }
            const auto& profile = activeCommandProfile();
            joystick_.setVelocityLimits(
                profile.vel_x_min,
                profile.vel_x_max,
                profile.vel_y_min,
                profile.vel_y_max,
                profile.ang_min,
                profile.ang_max);
            command = joystick_.velocityCommand(snapshot);
            event = joystick_.update(snapshot);
        }
        {
            std::lock_guard<std::mutex> lock(command_mutex_);
            // 仅平滑手柄速度变化。新数据流从零开始；停止和超时路径仍立即返回零。
            constexpr double kFilterTimeConstantSeconds = 0.25;
            constexpr double kNominalJoyPeriodSeconds = 0.05;  // 仅用于新数据流的首帧，后续使用实际消息间隔。
            const rclcpp::Time now = quadruped_common::system_now();
            const double elapsed = joystick_command_updated_at_.nanoseconds() == 0
                ? kNominalJoyPeriodSeconds
                : (now - joystick_command_updated_at_).seconds();
            const bool restart = !std::isfinite(elapsed) || elapsed < 0.0 ||
                                 elapsed > config_.command_timeout;
            if (restart) {
                joystick_command_ = quadruped_fsm::VelocityCommand{};
            }
            const double dt = restart ? kNominalJoyPeriodSeconds : elapsed;
            const double alpha = 1.0 - std::exp(-dt / kFilterTimeConstantSeconds);
            joystick_command_.vel_x += alpha * (command.vel_x - joystick_command_.vel_x);
            joystick_command_.vel_y += alpha * (command.vel_y - joystick_command_.vel_y);
            joystick_command_.ang += alpha * (command.ang - joystick_command_.ang);
            joystick_neutral_ = std::max({std::abs(snapshot.left_x), std::abs(snapshot.left_y),
                                          std::abs(snapshot.right_x)}) <= joystick_.config().deadzone;
            joystick_command_updated_at_ = now;
        }
        joystick_updated_at_.store(quadruped_common::system_now().seconds());
        joystick_fresh_.store(true);
        dispatchEvent(event);
    }

    quadruped_fsm::VelocityCommand currentCommand() const
    {
        const rclcpp::Time now = quadruped_common::system_now();
        std::lock_guard<std::mutex> lock(command_mutex_);
        if (config_.use_joystick_command) {
            if (joystick_fresh_.load() &&
                joystick_command_updated_at_.nanoseconds() != 0 &&
                (now - joystick_command_updated_at_).seconds() <=
                    config_.command_timeout) {
                return limitCommand(joystick_command_);
            }
            return quadruped_fsm::VelocityCommand{};
        }
        if (external_command_updated_at_.nanoseconds() != 0 &&
            (now - external_command_updated_at_).seconds() <= config_.command_timeout) {
            return limitCommand(external_command_);
        }
        return quadruped_fsm::VelocityCommand{};
    }

    quadruped_fsm::VelocityCommand limitCommand(
        quadruped_fsm::VelocityCommand command) const noexcept
    {
        const auto& profile = activeCommandProfile();
        command.vel_x = std::clamp(command.vel_x,
                                   static_cast<double>(profile.vel_x_min),
                                   static_cast<double>(profile.vel_x_max));
        command.vel_y = std::clamp(command.vel_y,
                                   static_cast<double>(profile.vel_y_min),
                                   static_cast<double>(profile.vel_y_max));
        command.ang = std::clamp(command.ang,
                                 static_cast<double>(profile.ang_min),
                                 static_cast<double>(profile.ang_max));
        return command;
    }

    const quadruped_policy::PolicyProfile& activeCommandProfile() const noexcept
    {
        const auto active_state = state();
        if (active_state == ControlState::ROLL_LEFT_ACTIVE ||
            active_state == ControlState::ROLL_RIGHT_ACTIVE) return roll_policy_profile_;
        if (active_state == ControlState::HANDSTAND_ACTIVE) return handstand_policy_profile_;
        if (active_state == ControlState::INVERTED_ACTIVE) return inverted_policy_profile_;
        return policy_profile_;
    }

    void setJointState(const JointArray& position, const JointArray& velocity,
                       const JointFeedbackInfo& feedback_info)
    {
        std::lock_guard<std::mutex> lock(joint_mutex_);
        joint_position_ = position;
        joint_velocity_ = velocity;
        joint_feedback_info_ = feedback_info;
        observation_sync_.pushJoints(position, velocity,
                                     feedback_info.received_monotonic_seconds,
                                     feedback_info.receive_sequence,
                                     feedback_info.topology_generation);
    }

    bool readJointState()
    {
        if (backend_ == nullptr) {
            return false;
        }
        JointArray position{};
        JointArray velocity{};
        JointFeedbackInfo feedback_info{};
        std::string error;
        if (!backend_->readJointState(position, velocity, &error, &feedback_info)) {
            return false;
        }
        setJointState(position, velocity, feedback_info);
        return true;
    }

    bool trajectorySample(const std::uint64_t snapshot, JointArray& target, bool& finished)
    {
        finished = false;
        std::lock_guard<std::mutex> lock(trajectory_mutex_);
        if (snapshot != state_generation_.load() || !pose_interpolator_.active()) {
            return false;
        }
        const double elapsed = (quadruped_common::system_now() - trajectory_started_at_).seconds();
        target = pose_interpolator_.sample(elapsed);
        finished = pose_interpolator_.finished(elapsed);
        return true;
    }

    static std::array<double, 9U> rotationFromQuaternion(
        const std::array<double, 4U>& quaternion)
    {
        const double w = quaternion[0];
        const double x = quaternion[1];
        const double y = quaternion[2];
        const double z = quaternion[3];
        return {{1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - z * w),
                 2.0 * (x * z + y * w), 2.0 * (x * y + z * w),
                 1.0 - 2.0 * (x * x + z * z), 2.0 * (y * z - x * w),
                 2.0 * (x * z - y * w), 2.0 * (y * z + x * w),
                 1.0 - 2.0 * (x * x + y * y)}};
    }

    void flipLoop()
    {
        rclcpp::WallRate rate(flip_policy_.policyHz());
        double last_sync_time = 0.0;
        double last_sync_progress = 0.0;
        std::uint64_t generation = 0U;
        while (rclcpp::ok() && running_.load()) {
            std::uint64_t snapshot;
            quadruped_flip_policy::FlipDirection direction;
            {
                std::lock_guard<std::mutex> transition_lock(transition_mutex_);
                snapshot = state_generation_.load();
                direction = flip_policy_direction_.load();
            }
            if (unpackState(snapshot) != ControlState::FLIP_ACTIVE) {
                last_sync_time = 0.0;
                last_sync_progress = 0.0;
                rate.sleep();
                continue;
            }
            const std::uint64_t current_generation = unpackGeneration(snapshot);
            if (current_generation != generation) {
                generation = current_generation;
                last_sync_time = 0.0;
                last_sync_progress = monotonicSeconds();
                flip_policy_.reset(direction);
            }
            ObservationSynchronizer::Frame synced{};
            std::string error;
            const double now = monotonicSeconds();
            if (!observation_sync_.sample(now, last_sync_time,
                                          std::min(config_.motor_feedback_timeout,
                                                   config_.imu_timeout),
                                          synced, &error)) {
                if (now - last_sync_progress >
                    std::min(config_.motor_feedback_timeout, config_.imu_timeout)) {
                    requestHardwareFault("Flip synchronized observation timed out: " + error, snapshot);
                }
                rate.sleep();
                continue;
            }
            quadruped_flip_policy::Observation observation{};
            for (std::size_t i = 0U; i < kMotorCount; ++i) {
                observation.joint_position[i] = static_cast<float>(synced.position[i]);
                observation.joint_velocity[i] = static_cast<float>(synced.velocity[i]);
            }
            for (std::size_t i = 0U; i < 3U; ++i) {
                observation.angular_velocity[i] = static_cast<float>(synced.angular_velocity[i]);
            }
            const auto rotation = rotationFromQuaternion(synced.orientation);
            for (std::size_t i = 0U; i < rotation.size(); ++i) {
                observation.actual_rotation[i] = static_cast<float>(rotation[i]);
            }
            quadruped_flip_policy::StepResult result{};
            const double inference_started = monotonicSeconds();
            if (!flip_policy_.step(direction, observation, result, &error)) {
                requestHardwareFault(error.empty() ? "Flip policy inference failed" : error, snapshot);
                rate.sleep();
                continue;
            }
            bool missed_frame = false;
            {
                std::lock_guard<std::mutex> lock(target_mutex_);
                std::lock_guard<std::mutex> io_lock(hardware_io_mutex_);
                if (snapshot == state_generation_.load()) {
                    missed_frame = static_cast<std::int64_t>(result.frame) > tracking_sent_frame_ + 1;
                    if (!missed_frame) {
                        std::copy(result.target.begin(), result.target.end(), target_.begin());
                        target_updated_at_ = synced.oldest_source_time;
                        tracking_target_final_ = result.finished;
                        tracking_target_frame_ = result.frame;
                    }
                }
            }
            if (missed_frame) {
                requestHardwareFault("flip reference frame was not sent before the next frame", snapshot);
                rate.sleep();
                continue;
            }
            recordFlipStep(direction, observation, result, synced, now,
                           (monotonicSeconds() - inference_started) * 1000.0);
            last_sync_time = synced.time;
            last_sync_progress = now;
            rate.sleep();
        }
    }

    void pdLoop()
    {
        rclcpp::WallRate rate(config_.pd_hz);
        const double flip_frame_timeout = 2.0 / flip_policy_.policyHz();
        while (rclcpp::ok() && running_.load()) {
            const bool feedback_read = readJointState();
            const quadruped_fsm::ControlState feedback_state = state();
            if (!feedback_read &&
                feedback_state != quadruped_fsm::ControlState::PRONE_DISABLED &&
                feedback_state != quadruped_fsm::ControlState::FAULT_STOP) {
                requestHardwareFault("motor feedback read failed in active state");
                rate.sleep();
                continue;
            }

            const std::uint64_t snapshot = state_generation_.load();
            const ControlState current_state = unpackState(snapshot);
            const std::uint64_t generation = unpackGeneration(snapshot);
            JointArray target{};
            JointArray kp{};
            JointArray kd{};
            bool should_send = false;
            double target_deadline = std::numeric_limits<double>::infinity();
            bool tracking_final_target = false;
            bool roll_final_target = false;
            std::int64_t tracking_frame = -1;
            bool interpolation_finished = false;

            switch (current_state) {
                case quadruped_fsm::ControlState::PRONE_DISABLED:
                case quadruped_fsm::ControlState::FAULT_STOP:
                    // 在状态切换沿执行 stop_and_flush，不在其后持续排入零增益帧。
                    break;
                case quadruped_fsm::ControlState::PRONE_ENABLED:
                    {
                        std::lock_guard<std::mutex> lock(target_mutex_);
                        target = hold_target_;
                    }
                    kp = config_.kp;
                    kd = config_.kd;
                    should_send = true;
                    break;
                case quadruped_fsm::ControlState::STANDING_UP:
                case quadruped_fsm::ControlState::LYING_DOWN:
                    if (!trajectorySample(snapshot, target, interpolation_finished)) {
                        requestHardwareFault("pose interpolator is not active", snapshot);
                        break;
                    }
                    kp = config_.kp;
                    kd = config_.kd;
                    should_send = true;
                    break;
                case quadruped_fsm::ControlState::STAND_HOLD:
                    target = config_.default_angles;
                    kp = config_.kp;
                    kd = config_.kd;
                    should_send = true;
                    break;
                case quadruped_fsm::ControlState::FLIP_ACTIVE:
                    {
                        std::lock_guard<std::mutex> lock(target_mutex_);
                        if (target_generation_ == generation) {
                            target = target_;
                            tracking_final_target = tracking_target_final_;
                            tracking_frame = tracking_target_frame_;
                            target_deadline = policyTargetDeadline();
                            should_send = true;
                        }
                    }
                    if (!should_send) {
                        requestHardwareFault("flip joint target missing", snapshot);
                        break;
                    }
                    kp = config_.kp;
                    kd = config_.kd;
                    break;
                case quadruped_fsm::ControlState::RL_ACTIVE:
                case quadruped_fsm::ControlState::GET_UP_ACTIVE:
                case quadruped_fsm::ControlState::HANDSTAND_ACTIVE:
                case quadruped_fsm::ControlState::INVERTED_ACTIVE:
                case quadruped_fsm::ControlState::ROLL_LEFT_ACTIVE:
                case quadruped_fsm::ControlState::ROLL_RIGHT_ACTIVE:
                    {
                        std::lock_guard<std::mutex> lock(target_mutex_);
                        if (target_generation_ == generation) {
                            target = target_;
                            roll_final_target = roll_target_final_;
                            if (config_.handstand_enabled ||
                                current_state == quadruped_fsm::ControlState::INVERTED_ACTIVE ||
                                current_state == quadruped_fsm::ControlState::ROLL_LEFT_ACTIVE ||
                                current_state == quadruped_fsm::ControlState::ROLL_RIGHT_ACTIVE) {
                                target_deadline = policyTargetDeadline();
                            }
                            should_send = true;
                        }
                    }
                    if (!should_send) {
                        requestHardwareFault("policy joint target missing or timed out", snapshot);
                        break;
                    }
                    kp = config_.kp;
                    kd = config_.kd;
                    break;
            }

            if (should_send && snapshot == state_generation_.load()) {
                std::string error;
                bool send_failed = false;
                bool target_expired = false;
                bool flip_expired = false;
                {
                    std::lock_guard<std::mutex> io_lock(hardware_io_mutex_);
                    const bool send_allowed = running_.load() && config_.actuationPermitted() &&
                        snapshot == state_generation_.load();
                    const double send_started = monotonicSeconds();
                    const bool tracking = current_state == ControlState::FLIP_ACTIVE;
                    target_expired = send_allowed && send_started > target_deadline;
                    flip_expired = send_allowed && tracking && tracking_final_sent_at_ == 0.0 &&
                        (send_started >= tracking_send_deadline_ ||
                         send_started - tracking_last_frame_sent_at_ > flip_frame_timeout);
                    if (send_allowed && !target_expired && !flip_expired) {
                        const bool sent = backend_ != nullptr &&
                            (tracking
                                 ? backend_->sendTrackingTargets(target, kp, kd,
                                                                  static_cast<double>(flip_policy_.runner(flip_policy_direction_.load())->torqueLimit()), &error)
                                 : (current_state == ControlState::GET_UP_ACTIVE
                                        ? backend_->sendGetUpTargets(target, kp, kd, &error)
                                        : backend_->sendTargets(target, kp, kd, &error)));
                        if (!sent) {
                            send_failed = true;
                        } else if ((current_state == ControlState::ROLL_LEFT_ACTIVE ||
                                    current_state == ControlState::ROLL_RIGHT_ACTIVE) &&
                                   roll_final_target && roll_final_sent_at_ == 0.0) {
                            roll_final_sent_at_ = monotonicSeconds();
                        } else if (tracking && tracking_frame > tracking_sent_frame_) {
                            const double sent_at = monotonicSeconds();
                            flip_expired = sent_at >= tracking_send_deadline_ ||
                                sent_at - tracking_last_frame_sent_at_ > flip_frame_timeout;
                            if (!flip_expired) {
                                tracking_last_frame_sent_at_ = sent_at;
                                tracking_sent_frame_ = tracking_frame;
                                if (tracking_final_target) tracking_final_sent_at_ = sent_at;
                            }
                        }
                    }
                }
                if (target_expired) {
                    requestHardwareFault("policy joint target timed out");
                } else if (flip_expired) {
                    requestHardwareFault("flip reference send timed out");
                } else if (send_failed) {
                    requestHardwareFault(error.empty() ? "motor target send failed" : error);
                }
            }

            if (interpolation_finished) {
                advanceStateMachine(snapshot);
            }
            rate.sleep();
        }
    }

    void recordPolicyFeedbackTiming(const JointFeedbackInfo& feedback,
                                    const std::uint64_t generation,
                                    const double policy_started,
                                    const double observation_used_at,
                                    const double imu_received_at,
                                    const double inference_time,
                                    const ObservationSynchronizer::Frame& synced,
                                    const std::uint64_t sync_skips)
    {
        // 这些统计仅由 RL 线程维护。报告时间窗口最大值，避免节流点采样掩盖短暂的陈旧帧问题。
        auto& timing = policy_feedback_timing_;
        if (timing.generation != generation || timing.window_started == 0.0) {
            timing = PolicyFeedbackTiming{};
            timing.generation = generation;
            timing.window_started = policy_started;
        }
        double oldest = std::numeric_limits<double>::infinity();
        double newest = -std::numeric_limits<double>::infinity();
        const bool comparable = timing.have_previous &&
            timing.previous_feedback.topology_generation == feedback.topology_generation;
        for (std::size_t i = 0U; i < kMotorCount; ++i) {
            const double received = feedback.received_monotonic_seconds[i];
            if (feedback.receive_sequence[i] == 0U || !std::isfinite(received)) {
                ++timing.missing;
                continue;
            }
            oldest = std::min(oldest, received);
            newest = std::max(newest, received);
            const double age = std::max(0.0, observation_used_at - received);
            if (age > timing.max_feedback_age) {
                timing.max_feedback_age = age;
                timing.oldest_joint = i;
            }
            if (comparable) {
                ++timing.compared;
                if (feedback.receive_sequence[i] ==
                    timing.previous_feedback.receive_sequence[i]) {
                    ++timing.repeated;
                }
            }
        }
        if (std::isfinite(oldest) && std::isfinite(newest)) {
            timing.max_feedback_span = std::max(timing.max_feedback_span, newest - oldest);
        }
        if (imu_received_at > 0.0) {
            timing.max_imu_age = std::max(timing.max_imu_age,
                                         observation_used_at - imu_received_at);
        }
        if (timing.have_previous) {
            timing.max_policy_period = std::max(timing.max_policy_period,
                                                policy_started - timing.previous_policy_started);
        }
        timing.max_inference_time = std::max(timing.max_inference_time, inference_time);
        timing.max_sync_age = std::max(timing.max_sync_age,
                                       observation_used_at - synced.time);
        timing.max_sync_source_age = std::max(timing.max_sync_source_age,
                                              observation_used_at - synced.oldest_source_time);
        timing.max_sync_bracket = std::max(timing.max_sync_bracket,
                                           synced.max_interpolation_span);
        timing.previous_policy_started = policy_started;
        timing.previous_feedback = feedback;
        timing.have_previous = true;
        ++timing.frames;

        const double now = monotonicSeconds();
        if (now - timing.window_started >= 1.0) {
            const ObsRecorder::Stats obs_stats = obs_recorder_.stats();
            RCLCPP_INFO(rclcpp::get_logger("quadruped_deploy"), "[Timing] RL samples=%llu max_feedback_age_ms=%.3f oldest_joint=%zu "
                     "max_feedback_span_ms=%.3f repeated_joint_samples=%llu/%llu "
                     "missing_joint_samples=%llu max_imu_age_ms=%.3f "
                     "max_policy_period_ms=%.3f max_inference_ms=%.3f "
                     "max_sync_age_ms=%.3f max_sync_source_age_ms=%.3f "
                     "max_sync_bracket_ms=%.3f sync_skips=%llu "
                     "polls_sent/busy/failed=%llu/%llu/%llu "
                     "obslog_written/dropped=%llu/%llu obslog_depth=%zu "
                     "obslog_max_enqueue_us=%.3f obslog_errors=%llu",
                     static_cast<unsigned long long>(timing.frames),
                     timing.max_feedback_age * 1000.0, timing.oldest_joint,
                     timing.max_feedback_span * 1000.0,
                     static_cast<unsigned long long>(timing.repeated),
                     static_cast<unsigned long long>(timing.compared),
                     static_cast<unsigned long long>(timing.missing),
                     timing.max_imu_age * 1000.0, timing.max_policy_period * 1000.0,
                     timing.max_inference_time * 1000.0,
                     timing.max_sync_age * 1000.0, timing.max_sync_source_age * 1000.0,
                     timing.max_sync_bracket * 1000.0,
                     static_cast<unsigned long long>(sync_skips),
                     static_cast<unsigned long long>(feedback_polls_sent_.load()),
                     static_cast<unsigned long long>(feedback_polls_busy_.load()),
                     static_cast<unsigned long long>(feedback_polls_failed_.load()),
                     static_cast<unsigned long long>(obs_stats.written),
                     static_cast<unsigned long long>(obs_stats.dropped),
                     obs_stats.queue_depth,
                     static_cast<double>(obs_stats.enqueue_ns_max) / 1000.0,
                     static_cast<unsigned long long>(obs_stats.write_failures));
            timing.window_started = now;
            timing.max_feedback_age = timing.max_feedback_span = timing.max_imu_age = 0.0;
            timing.max_policy_period = timing.max_inference_time = 0.0;
            timing.max_sync_age = timing.max_sync_source_age = timing.max_sync_bracket = 0.0;
            timing.frames = timing.repeated = timing.compared = timing.missing = 0U;
        }
    }

    // 创建本次运行的观测日志。日志尽力记录：失败时禁用并报告，但不阻止部署。
    void startObsLogging()
    {
        ObsRecorder::Config config;
        config.enabled = config_.obs_logging_enabled;
        config.save_path = config_.obs_logging_save_path;
        config.max_storage_gb = config_.obs_logging_max_storage_gb;

        ObsRecorder::Provenance provenance;
        provenance.policy_name = config_.policy_name + "+" + config_.roll_policy_name;
        provenance.model_path = config_.policy_model_path + ";" +
            config_.roll_left_policy_model_path + ";" + config_.roll_right_policy_model_path;
        provenance.config_path = config_.policy_config_path + ";" +
            config_.roll_policy_config_path;
        provenance.history_length = policy_profile_.history_length;
        provenance.single_observation_size =
            policy_profile_.single_observation_size;
        provenance.action_size = policy_profile_.action_size;
        provenance.history_order = std::string(
            quadruped_policy::historyOrderName(policy_profile_.history_order)) + ";" +
            quadruped_policy::historyOrderName(roll_policy_profile_.history_order);
        if (config_.handstand_enabled) {
            provenance.policy_name += "+" + handstand_policy_profile_.policy_name;
            provenance.model_path += ";" + config_.handstand_policy_model_path;
            provenance.config_path += ";" + config_.handstand_policy_config_path;
            provenance.history_order += std::string(";") +
                quadruped_policy::historyOrderName(handstand_policy_profile_.history_order);
        }
        provenance.action_scale.assign(policy_profile_.action_scale.begin(),
                                       policy_profile_.action_scale.end());
        provenance.default_joint_position.assign(
            policy_profile_.default_joint_position.begin(),
            policy_profile_.default_joint_position.end());

        std::string error;
        if (!obs_recorder_.start(config, provenance, &error)) {
            RCLCPP_WARN(rclcpp::get_logger("quadruped_deploy"), "[ObsLog] observation logging unavailable: %s",
                     error.c_str());
            return;
        }
        if (!obs_recorder_.enabled()) {
            RCLCPP_INFO(rclcpp::get_logger("quadruped_deploy"), "[ObsLog] observation logging disabled by configuration");
            return;
        }
        RCLCPP_INFO(rclcpp::get_logger("quadruped_deploy"), "[ObsLog] recording to %s (policy=%s)",
                 obs_recorder_.path().c_str(), config_.policy_name.c_str());
    }

    void startFlipLogging()
    {
        if (!config_.obs_logging_enabled || config_.obs_logging_save_path.empty()) {
            return;
        }
        std::error_code filesystem_error;
        std::filesystem::create_directories(config_.obs_logging_save_path,
                                             filesystem_error);
        if (filesystem_error) {
            RCLCPP_WARN(rclcpp::get_logger("quadruped_deploy"),
                        "[FlipLog] cannot create log directory: %s",
                        filesystem_error.message().c_str());
            return;
        }
        const std::string path = config_.obs_logging_save_path + "/flip-" +
            std::to_string(static_cast<long long>(std::time(nullptr))) + ".csv";
        flip_log_.open(path, std::ios::out | std::ios::trunc);
        if (!flip_log_.is_open()) {
            RCLCPP_WARN(rclcpp::get_logger("quadruped_deploy"),
                        "[FlipLog] failed to open %s", path.c_str());
            return;
        }
        flip_log_path_ = path;
        flip_log_ << "frame,policy_time,monotonic_time,inference_ms";
        for (std::size_t i = 0; i < quadruped_flip_policy::kObservationSize; ++i) {
            flip_log_ << ",input_" << i;
        }
        for (std::size_t i = 0; i < quadruped_flip_policy::kActionSize; ++i) {
            flip_log_ << ",action_" << i;
        }
        for (std::size_t i = 0; i < kMotorCount; ++i) flip_log_ << ",target_" << i;
        for (std::size_t i = 0; i < kMotorCount; ++i) flip_log_ << ",feedback_q_" << i;
        for (std::size_t i = 0; i < kMotorCount; ++i) flip_log_ << ",feedback_dq_" << i;
        for (std::size_t i = 0; i < kMotorCount; ++i) flip_log_ << ",reference_q_" << i;
        for (std::size_t i = 0; i < kMotorCount; ++i) flip_log_ << ",reference_dq_" << i;
        flip_log_ << ",omega_x,omega_y,omega_z";
        for (std::size_t i = 0; i < 9U; ++i) flip_log_ << ",actual_R_" << i;
        flip_log_ << ",reference_quat_w,reference_quat_x,reference_quat_y,reference_quat_z\n";
        flip_log_running_.store(true);
        flip_log_thread_ = std::thread(&DeployNode::flipLogLoop, this);
        RCLCPP_INFO(rclcpp::get_logger("quadruped_deploy"),
                    "[FlipLog] recording to %s", path.c_str());
    }

    void stopFlipLogging() noexcept
    {
        {
            std::lock_guard<std::mutex> lock(flip_log_mutex_);
            flip_log_running_.store(false);
        }
        flip_log_wake_.notify_one();
        if (flip_log_thread_.joinable()) flip_log_thread_.join();
        if (flip_log_.is_open()) flip_log_.close();
    }

    void flipLogLoop() noexcept
    {
        while (true) {
            std::string row;
            {
                std::unique_lock<std::mutex> lock(flip_log_mutex_);
                flip_log_wake_.wait(lock, [this] {
                    return !flip_log_running_.load() || !flip_log_queue_.empty();
                });
                if (flip_log_queue_.empty() && !flip_log_running_.load()) return;
                row = std::move(flip_log_queue_.front());
                flip_log_queue_.pop_front();
            }
            if (flip_log_.is_open()) flip_log_ << row;
        }
    }

    void recordFlipStep(const quadruped_flip_policy::FlipDirection direction,
                        const quadruped_flip_policy::Observation& observation,
                        const quadruped_flip_policy::StepResult& result,
                        const ObservationSynchronizer::Frame& synced,
                        const double monotonic_time,
                        const double inference_ms)
    {
        if (!flip_log_.is_open()) return;
        const auto* runner = flip_policy_.runner(direction);
        if (runner == nullptr) return;
        const auto& reference = runner->referenceFrame(result.frame);
        std::ostringstream row;
        row << result.frame << ',' << std::setprecision(17)
            << static_cast<double>(reference.time) << ','
            << monotonic_time << ',' << inference_ms;
        for (float value : runner->lastInput()) row << ',' << value;
        for (float value : result.action) row << ',' << value;
        for (float value : result.target) row << ',' << value;
        for (double value : synced.position) row << ',' << value;
        for (double value : synced.velocity) row << ',' << value;
        for (float value : reference.joint_position) row << ',' << value;
        for (float value : reference.joint_velocity) row << ',' << value;
        for (float value : observation.angular_velocity) row << ',' << value;
        for (float value : observation.actual_rotation) row << ',' << value;
        for (float value : reference.body_quaternion) row << ',' << value;
        row << '\n';
        {
            std::lock_guard<std::mutex> lock(flip_log_mutex_);
            constexpr std::size_t kMaxQueuedRows = 256U;
            if (flip_log_queue_.size() < kMaxQueuedRows) {
                flip_log_queue_.push_back(row.str());
            }
        }
        flip_log_wake_.notify_one();
    }

    // 将一个控制步复制到观测日志。记录器只入队，因此策略线程不调用文件系统。
    void recordObsStep(const ControlState active_state, std::uint64_t generation,
                       double policy_time,
                       double observation_used_at,
                       double inference_seconds,
                       const quadruped_policy::PolicyInput& policy_input,
                       const quadruped_policy::Action& raw_action,
                       const CommandAction& limited_action,
                       const CommandJointArray& joint_target)
    {
        if (!obs_recorder_.started()) {
            return;
        }
        // 当前观测日志格式固定记录 5 x 47 的普通策略输入。姿态策略的
        // 5 x 48 返回进度合同不截断写入，避免生成语义不完整的日志。
        if (policy_input.size() != kObsInputSize) {
            return;
        }
        ObsRecord record;
        record.generation = generation;
        record.fsm_state = static_cast<std::uint32_t>(active_state);
        record.policy_time = policy_time;
        record.monotonic_time = observation_used_at;
        record.inference_ms = inference_seconds * 1000.0;
        record.policy_input.fill(0.0F);
        const std::size_t input_count = std::min(
            record.policy_input.size(), policy_input.size());
        for (std::size_t i = 0U; i < input_count; ++i) {
            record.policy_input[i] = policy_input[i];
        }
        for (std::size_t i = 0U; i < record.raw_action.size(); ++i) {
            record.raw_action[i] = raw_action[i];
            record.limited_action[i] = limited_action[i];
            record.joint_target[i] = static_cast<float>(joint_target[i]);
        }
        obs_recorder_.record(record);
    }

    void rlLoop()
    {
        rclcpp::WallRate rate(config_.rl_hz);
        std::uint64_t sync_generation = 0U;
        std::uint64_t sync_skips = 0U;
        double sync_time_origin = 0.0;
        double last_sync_time = 0.0;
        double last_sync_progress = 0.0;
        const double sync_timeout = std::min(config_.motor_feedback_timeout,
                                             config_.imu_timeout);
        while (rclcpp::ok() && running_.load()) {
            const auto snapshot = state_generation_.load();
            const auto active_state = unpackState(snapshot);
            const bool roll_active = active_state == ControlState::ROLL_LEFT_ACTIVE ||
                active_state == ControlState::ROLL_RIGHT_ACTIVE;
            const bool runtime_permitted = roll_active ? config_.rollPermitted() : config_.rlPermitted();
            if (!usesPolicy(active_state) || !runtime_permitted) {
                rate.sleep();
                continue;
            }

            const std::uint64_t generation = unpackGeneration(snapshot);
            const double policy_started = monotonicSeconds();
            if (policy_context_generation_ != generation) {
                resetPolicyHistory(generation);
            }
            if (sync_generation != generation) {
                sync_generation = generation;
                sync_skips = 0U;
                sync_time_origin = last_sync_time = 0.0;
                last_sync_progress = policy_started;
            }

            ObservationSynchronizer::Frame synced{};
            std::string error;
            if (!observation_sync_.sample(monotonicSeconds(), last_sync_time,
                                           sync_timeout, synced, &error)) {
                ++sync_skips;
                // 仅在现有反馈超时范围内保持上一目标。不将重复或来源时间不一致的观测压入历史。
                if (snapshot != state_generation_.load()) {
                    rate.sleep();
                    continue;
                }
                if (monotonicSeconds() - last_sync_progress > sync_timeout) {
                    requestHardwareFault("synchronized observation timed out: " + error, snapshot);
                } else {
                    RCLCPP_WARN_THROTTLE(rclcpp::get_logger("quadruped_deploy"), quadruped_common::steady_clock(), 1000, "[Timing] waiting for synchronized observation: %s",
                                      error.c_str());
                }
                rate.sleep();
                continue;
            }
            if (last_sync_time == 0.0) {
                sync_time_origin = synced.time;
            }
            // 传感器派生项和步态相位使用统一接收时间参考；command 和 last_action 保留策略步语义。
            policy_elapsed_seconds_ = synced.time - sync_time_origin;
            if (roll_active) {
                policy_elapsed_seconds_ = std::min(
                    policy_elapsed_seconds_,
                    static_cast<double>(roll_policy_profile_.phase_period_seconds) -
                        1.0 / config_.rl_hz);
            }
            const quadruped_fsm::VelocityCommand command = currentCommand();

            quadruped_policy::ObservationInput input{};
            const double observation_used_at = monotonicSeconds();
            for (std::size_t i = 0U; i < 3U; ++i) {
                input.base_angular_velocity[i] =
                    static_cast<float>(synced.angular_velocity[i]);
                input.projected_gravity[i] =
                    static_cast<float>(synced.projected_gravity[i]);
            }
            const bool handstand_active = active_state == ControlState::HANDSTAND_ACTIVE;
            const bool inverted_active = active_state == ControlState::INVERTED_ACTIVE;
            const bool posture_active = handstand_active || inverted_active;
            const bool posture_return_active = posture_active &&
                posture_return_requested_.load() &&
                posture_return_generation_.load() == generation;
            const bool get_up_active = active_state == ControlState::GET_UP_ACTIVE;
            const bool vision_active = config_.vision_policy_enabled &&
                active_state == ControlState::RL_ACTIVE;
            input.command = (get_up_active || roll_active || posture_return_active)
                ? std::array<float, 3>{{0.0F, 0.0F, 0.0F}}
                : std::array<float, 3>{{static_cast<float>(command.vel_x),
                                      static_cast<float>(command.vel_y),
                                      static_cast<float>(command.ang)}};
            for (std::size_t i = 0U; i < kMotorCount; ++i) {
                input.joint_position[i] = static_cast<float>(synced.position[i]);
                input.joint_velocity[i] = static_cast<float>(synced.velocity[i]);
                input.last_action[i] = last_action_[i];
            }
            input.policy_time = policy_elapsed_seconds_;

            const auto& active_profile = handstand_active ? handstand_policy_profile_ :
                (inverted_active ? inverted_policy_profile_ :
                (get_up_active ? get_up_policy_profile_ :
                (roll_active ? roll_policy_profile_ : policy_profile_)));
            quadruped_policy::PolicyInput locomotion_input;
            quadruped_policy::VisionHistoryInput vision_history{};
            quadruped_policy::VisionDepthInput vision_depth{};
            if (vision_active) {
                quadruped_policy::VisionObservationFrame frame{};
                if (!quadruped_policy::buildVisionObservationFrame(
                        input, policy_profile_.default_joint_position,
                        frame, &error)) {
                    requestHardwareFault(error.empty()
                        ? "invalid visual policy observation" : error,
                        snapshot);
                    rate.sleep();
                    continue;
                }
                vision_policy_history_.push(frame);
                vision_history = vision_policy_history_.oldestFirst();
                if (!depth_preprocessor_.sample(
                        observation_used_at, config_.vision_depth_timeout,
                        vision_depth, nullptr, &error)) {
                    vision_depth_ready_.store(false);
                    requestHardwareFault(error.empty()
                        ? "D435i depth stream timed out" : error, snapshot);
                    rate.sleep();
                    continue;
                }
            } else if (posture_active) {
                quadruped_policy::ObservationFrame frame{};
                auto& active_builder = handstand_active
                    ? handstand_observation_builder_
                    : inverted_observation_builder_;
                if (!active_builder.tryBuild(input, frame, &error)) {
                    requestHardwareFault(error.empty() ? "invalid policy observation" : error, snapshot);
                    rate.sleep();
                    continue;
                }
                quadruped_policy::PostureObservationFrame posture_frame{};
                std::copy(frame.begin(), frame.end(), posture_frame.begin());
                if (posture_return_active) {
                    const std::uint64_t duration_steps = std::max<std::uint64_t>(
                        1U, static_cast<std::uint64_t>(std::llround(
                            active_profile.return_duration_seconds * config_.rl_hz)));
                    const std::uint64_t completed_steps =
                        posture_return_completed_steps_.load();
                    posture_frame[quadruped_policy::kPostureObservationSize - 1U] =
                        std::min(1.0F, static_cast<float>(completed_steps + 1U) /
                                           static_cast<float>(duration_steps));
                }
                auto& active_history = handstand_active
                    ? handstand_policy_history_
                    : inverted_policy_history_;
                active_history.push(posture_frame);
                locomotion_input = active_history.flatten(active_profile.history_order);
            } else {
                auto& active_builder = get_up_active ? get_up_observation_builder_ :
                    (roll_active ? roll_observation_builder_ : observation_builder_);
                auto& active_history = get_up_active ? get_up_policy_history_ :
                    (roll_active ? roll_policy_history_ : policy_history_);
                quadruped_policy::ObservationFrame frame{};
                if (!active_builder.tryBuild(input, frame, &error)) {
                    requestHardwareFault(error.empty() ? "invalid policy observation" : error, snapshot);
                    rate.sleep();
                    continue;
                }
                active_history.push(frame);
                locomotion_input = active_history.flatten(active_profile.history_order);
            }
            quadruped_policy::Action action{};
            const double inference_started = monotonicSeconds();
            auto& active_policy = handstand_active ? handstand_policy_ :
                (inverted_active ? inverted_policy_ :
                (get_up_active ? get_up_policy_ :
                (active_state == ControlState::ROLL_LEFT_ACTIVE ? roll_left_policy_ :
                (active_state == ControlState::ROLL_RIGHT_ACTIVE ? roll_right_policy_ : policy_))));
            if ((get_up_active && !get_up_policy_ready_.load()) ||
                (active_state == ControlState::ROLL_LEFT_ACTIVE && !roll_left_policy_ready_.load()) ||
                (active_state == ControlState::ROLL_RIGHT_ACTIVE && !roll_right_policy_ready_.load()) ||
                (inverted_active && !inverted_policy_ready_.load()) ||
                (active_state == ControlState::RL_ACTIVE && !policy_ready_.load())) {
                requestHardwareFault("selected locomotion policy is unavailable", snapshot);
                rate.sleep();
                continue;
            }
            bool inference_succeeded = false;
            if (vision_active) {
                quadruped_policy::VisionPolicyTelemetry telemetry{};
                inference_succeeded = vision_policy_.tryInfer(
                    vision_history, vision_depth, action, &telemetry, &error);
                if (inference_succeeded) {
                    RCLCPP_DEBUG_THROTTLE(
                        rclcpp::get_logger("quadruped_deploy"),
                        quadruped_common::steady_clock(), 1000,
                        "[Vision] gate=(%.3f, %.3f) open=(%.0f, %.0f) log_var=%.3f",
                        telemetry.raw_gate[0], telemetry.raw_gate[1],
                        telemetry.gate_open[0], telemetry.gate_open[1],
                        telemetry.log_var_mean);
                }
            } else {
                inference_succeeded = active_policy.tryInfer(
                    locomotion_input, action, &error);
            }
            if (!inference_succeeded) {
                requestHardwareFault(error.empty() ? "policy inference failed" : error, snapshot);
                rate.sleep();
                continue;
            }
            const double inference_time = monotonicSeconds() - inference_started;
            if (!quadruped_policy::allFinite(action)) {
                requestHardwareFault("policy produced a non-finite action", snapshot);
                rate.sleep();
                continue;
            }
            if (snapshot != state_generation_.load()) {
                rate.sleep();
                continue;
            }

            CommandJointArray previous_target{};
            {
                std::lock_guard<std::mutex> target_lock(target_mutex_);
                previous_target = target_;
            }
            CommandJointArray default_position{};
            CommandJointArray action_scale{};
            for (std::size_t i = 0U; i < kMotorCount; ++i) {
                default_position[i] = static_cast<double>(
                    active_profile.default_joint_position[i]);
                action_scale[i] = static_cast<double>(
                    active_profile.action_scale[i]);
            }
            CommandAction limited_action{};
            CommandJointArray target{};
            const bool command_valid = get_up_active
                ? buildUnclippedPolicyCommand(
                      action, default_position, action_scale,
                      limited_action, target, &error)
                : limitPolicyCommand(
                      action, last_action_, previous_target, default_position,
                      action_scale, command_limits_, limited_action, target,
                      &error);
            if (!command_valid) {
                requestHardwareFault(
                    error.empty() ? "policy command safety limiter failed" : error, snapshot);
                rate.sleep();
                continue;
            }
            bool published = false;
            {
                std::lock_guard<std::mutex> target_lock(target_mutex_);
                if (snapshot == state_generation_.load()) {
                    target_ = target;
                    target_generation_ = generation;
                    target_updated_at_ = observation_used_at;
                    roll_target_final_ = roll_active &&
                        policy_elapsed_seconds_ >=
                            static_cast<double>(roll_policy_profile_.phase_period_seconds) -
                                1.0 / config_.rl_hz;
                    published = true;
                }
            }
            if (!published) {
                rate.sleep();
                continue;
            }
            last_action_ = limited_action;
            bool posture_return_finished = false;
            if (posture_return_active) {
                const std::uint64_t duration_steps = std::max<std::uint64_t>(
                    1U, static_cast<std::uint64_t>(std::llround(
                        active_profile.return_duration_seconds * config_.rl_hz)));
                const std::uint64_t hold_steps = static_cast<std::uint64_t>(
                    std::llround(active_profile.return_hold_seconds * config_.rl_hz));
                const std::uint64_t completed_steps =
                    posture_return_completed_steps_.fetch_add(1U) + 1U;
                posture_return_finished = completed_steps >= duration_steps + hold_steps;
            }
            if (!vision_active) {
                recordObsStep(active_state, generation, policy_elapsed_seconds_, observation_used_at,
                              inference_time, locomotion_input, action, limited_action, target);
            }
            last_sync_time = synced.time;
            last_sync_progress = monotonicSeconds();
            JointFeedbackInfo feedback_info{};
            feedback_info.received_monotonic_seconds = synced.joint_received_at;
            feedback_info.receive_sequence = synced.joint_sequence;
            feedback_info.topology_generation = synced.topology_generation;
            recordPolicyFeedbackTiming(feedback_info, generation, policy_started,
                                       observation_used_at, synced.imu_received_at,
                                       inference_time, synced, sync_skips);
            if (posture_return_finished) {
                completePostureReturn(snapshot);
            }
            rate.sleep();
        }
    }

    void motorMonitorLoop()
    {
        rclcpp::WallRate rate(config_.safety_monitor_hz);
        while (rclcpp::ok() && running_.load()) {
            bool motor_healthy = false;
            std::string motor_error;
            // SDK 以缓存提供反馈。即使在启动宽限期也要持续轮询，否则初始查询最终过期，节点只会重复发布陈旧值。
            if (backend_ != nullptr) {
                std::string poll_error;
                MotorFeedbackQueryResult poll_result;
                {
                    // 遵循控制与停止路径的锁顺序；记录日志、检查健康状态或派发 FSM 事件前释放锁。
                    std::lock_guard<std::mutex> io_lock(hardware_io_mutex_);
                    poll_result = backend_->requestMotorFeedback(&poll_error);
                }
                if (poll_result == MotorFeedbackQueryResult::sent) {
                    feedback_polls_sent_.fetch_add(1U);
                } else if (poll_result == MotorFeedbackQueryResult::busy) {
                    feedback_polls_busy_.fetch_add(1U);
                } else {
                    feedback_polls_failed_.fetch_add(1U);
                    RCLCPP_WARN_THROTTLE(rclcpp::get_logger("quadruped_deploy"), quadruped_common::steady_clock(), 1000,
                                      "[Safety] motor feedback poll failed: %s",
                                      poll_error.c_str());
                }
            }
            // 查询写入期间可能收到响应，因此不能用写入前捕获的时间判断响应接收时间。
            const rclcpp::Time now = quadruped_common::system_now();
            if (config_.motor_protection_enabled && backend_ != nullptr &&
                (now - initialized_at_).seconds() >= config_.motor_startup_grace) {
                motor_healthy = backend_->feedbackHealthy(
                    now.seconds(), config_.motor_feedback_timeout,
                    config_.motor_position_threshold,
                    config_.motor_velocity_threshold, &motor_error);
            } else if (!config_.motor_protection_enabled) {
                motor_error = "motor protection is disabled";
            }
            std::array<double, 3> angular_velocity{};
            std::array<double, 3> gravity{};
            {
                std::lock_guard<std::mutex> lock(imu_mutex_);
                angular_velocity = angular_velocity_;
                gravity = projected_gravity_;
            }
            std::string imu_error;
            const bool imu_healthy = safety_monitor_.imuHealthy(
                now.seconds(), imu_updated_at_.load(), angular_velocity, gravity,
                &imu_error);
            bool joystick_fresh = true;
            if (config_.use_joystick_command) {
                const double updated = joystick_updated_at_.load();
                const double age = now.seconds() - updated;
                joystick_fresh = std::isfinite(updated) && updated > 0.0 &&
                                 std::isfinite(age) && age >= -0.05 &&
                                 age <= config_.joystick_timeout;
            }
            const bool old_motor = motor_comm_healthy_.exchange(motor_healthy);
            const bool old_imu = imu_healthy_.exchange(imu_healthy);
            const bool old_joystick =
                joystick_fresh_.exchange(joystick_fresh);
            if (old_motor != motor_healthy) {
                if (motor_healthy) {
                    RCLCPP_INFO(rclcpp::get_logger("quadruped_deploy"), "[Safety] motor feedback is healthy");
                } else {
                    RCLCPP_WARN(rclcpp::get_logger("quadruped_deploy"), "[Safety] motor feedback is unhealthy%s%s",
                             motor_error.empty() ? "" : ": ",
                             motor_error.empty() ? "" : motor_error.c_str());
                }
            }
            if (old_imu != imu_healthy) {
                if (imu_healthy) {
                    RCLCPP_INFO(rclcpp::get_logger("quadruped_deploy"), "[Safety] IMU is now healthy");
                } else {
                    RCLCPP_WARN(rclcpp::get_logger("quadruped_deploy"), "[Safety] IMU is unhealthy%s%s",
                             imu_error.empty() ? "" : ": ",
                             imu_error.empty() ? "" : imu_error.c_str());
                }
            }
            if (old_joystick != joystick_fresh) {
                if (joystick_fresh) {
                    RCLCPP_INFO(rclcpp::get_logger("quadruped_deploy"), "[Joystick] stream restored; fresh button commands accepted "
                             "without neutral rearm");
                } else {
                    RCLCPP_WARN(rclcpp::get_logger("quadruped_deploy"), "[Joystick] stream timed out; lowering to SIT "
                             "(an active flip completes before lowering)");
                }
            }
            advanceStateMachine();
            rate.sleep();
        }
    }

    void requestHardwareFault(const std::string& reason, const std::uint64_t expected_snapshot = 0U)
    {
        std::lock_guard<std::mutex> transition_lock(transition_mutex_);
        const auto snapshot = state_generation_.load();
        if (unpackState(snapshot) == ControlState::FAULT_STOP ||
            (expected_snapshot != 0U && expected_snapshot != snapshot)) {
            return;
        }
        RCLCPP_ERROR_THROTTLE(rclcpp::get_logger("quadruped_deploy"), quadruped_common::steady_clock(), 1000, "[Safety] %s", reason.c_str());
        forceHardwareFault();
    }

    bool stopHardwareNow()
    {
        std::lock_guard<std::mutex> io_lock(hardware_io_mutex_);
        return backend_ != nullptr &&
               backend_->stopAndFlush(config_.stop_repetitions);
    }

    void logLoop()
    {
        rclcpp::WallRate rate(10.0);
        while (rclcpp::ok() && running_.load()) {
            sensor_msgs::msg::JointState state_message;
            sensor_msgs::msg::JointState target_message;
            state_message.header.stamp = quadruped_common::system_now();
            target_message.header.stamp = state_message.header.stamp;
            JointArray position{};
            JointArray velocity{};
            JointArray target{};
            {
                std::lock_guard<std::mutex> lock(joint_mutex_);
                position = joint_position_;
                velocity = joint_velocity_;
            }
            {
                std::lock_guard<std::mutex> lock(target_mutex_);
                target = target_;
            }
            state_message.name.reserve(kMotorCount);
            state_message.position.reserve(kMotorCount);
            state_message.velocity.reserve(kMotorCount);
            target_message.position.reserve(kMotorCount);
            for (std::size_t i = 0U; i < kMotorCount; ++i) {
                state_message.name.push_back("j" + std::to_string(i));
                state_message.position.push_back(position[i]);
                state_message.velocity.push_back(velocity[i]);
                target_message.position.push_back(target[i]);
            }
            pub_state_->publish(state_message);
            pub_target_->publish(target_message);
            rate.sleep();
        }
    }

private:
    rclcpp::Node::SharedPtr nh_;
    rclcpp::Node::SharedPtr private_nh_;
    DeployConfig config_{};
    std::shared_ptr<RobotBackend> backend_;

    quadruped_fsm::ControlStateMachine fsm_;
    quadruped_fsm::JoystickInterpreter joystick_;
    quadruped_fsm::PoseInterpolator pose_interpolator_;
    quadruped_policy::ObservationBuilder observation_builder_;
    quadruped_policy::ObservationBuilder roll_observation_builder_;
    quadruped_policy::ObservationBuilder get_up_observation_builder_;
    quadruped_policy::ObservationBuilder inverted_observation_builder_;
    quadruped_policy::ObservationBuilder handstand_observation_builder_;
    quadruped_policy::ObservationHistory policy_history_;
    quadruped_policy::VisionObservationHistory vision_policy_history_;
    quadruped_policy::ObservationHistory roll_policy_history_;
    quadruped_policy::ObservationHistory get_up_policy_history_;
    quadruped_policy::PostureObservationHistory inverted_policy_history_;
    quadruped_policy::PostureObservationHistory handstand_policy_history_;
    ObservationSynchronizer observation_sync_;
    DepthPreprocessor depth_preprocessor_;
    ObsRecorder obs_recorder_;
    quadruped_policy::PolicyProfile policy_profile_;
    quadruped_policy::PolicyProfile roll_policy_profile_;
    quadruped_policy::PolicyProfile get_up_policy_profile_;
    quadruped_policy::PolicyProfile handstand_policy_profile_;
    quadruped_policy::PolicyProfile inverted_policy_profile_;
    quadruped_policy::RknnPolicyRunner policy_;
    quadruped_policy::VisionPolicyRunner vision_policy_;
    quadruped_policy::RknnPolicyRunner roll_left_policy_;
    quadruped_policy::RknnPolicyRunner roll_right_policy_;
    quadruped_policy::RknnPolicyRunner get_up_policy_;
    quadruped_policy::RknnPolicyRunner handstand_policy_;
    quadruped_policy::RknnPolicyRunner inverted_policy_;
    quadruped_flip_policy::FlipRknnPolicyBank flip_policy_;
    std::ofstream flip_log_;
    std::string flip_log_path_;
    std::thread flip_log_thread_;
    std::mutex flip_log_mutex_;
    std::condition_variable flip_log_wake_;
    std::deque<std::string> flip_log_queue_;
    std::atomic<bool> flip_log_running_{false};
    SafetyMonitor safety_monitor_;
    PolicyCommandLimits command_limits_{};

    std::atomic<bool> running_{false};
    std::atomic<bool> policy_ready_{false};
    std::atomic<bool> vision_depth_ready_{false};
    std::atomic<bool> roll_left_policy_ready_{false};
    std::atomic<bool> roll_right_policy_ready_{false};
    std::atomic<bool> get_up_policy_ready_{false};
    std::atomic<bool> inverted_policy_ready_{false};
    std::atomic<bool> posture_return_requested_{false};
    std::atomic<std::uint64_t> posture_return_generation_{0U};
    std::atomic<std::uint64_t> posture_return_completed_steps_{0U};
    std::atomic<bool> flip_policy_ready_{false};
    std::atomic<std::uint64_t> state_generation_{packState(ControlState::PRONE_DISABLED, 1U)};
    std::atomic<bool> motor_comm_healthy_{false};
    std::atomic<bool> imu_healthy_{false};
    std::atomic<double> imu_updated_at_{0.0};
    std::atomic<std::uint64_t> feedback_polls_sent_{0U};
    std::atomic<std::uint64_t> feedback_polls_busy_{0U};
    std::atomic<std::uint64_t> feedback_polls_failed_{0U};
    std::atomic<bool> joystick_fresh_{false};
    std::atomic<double> joystick_updated_at_{0.0};

    mutable std::mutex fsm_mutex_;
    mutable std::mutex transition_mutex_;
    mutable std::mutex joystick_mutex_;
    mutable std::mutex imu_mutex_;
    mutable std::mutex command_mutex_;
    mutable std::mutex joint_mutex_;
    mutable std::mutex target_mutex_;
    mutable std::mutex trajectory_mutex_;
    bool front_flip_enabled_{false};
    std::atomic<quadruped_flip_policy::FlipDirection> flip_policy_direction_{
        quadruped_flip_policy::FlipDirection::BACK};
    bool tracking_target_final_{false};
    bool roll_target_final_{false};
    std::int64_t tracking_target_frame_{-1};
    std::int64_t tracking_sent_frame_{-1};
    double tracking_send_deadline_{0.0};
    double tracking_final_sent_at_{0.0};
    double tracking_last_frame_sent_at_{0.0};
    double roll_send_deadline_{0.0};
    double roll_final_sent_at_{0.0};
    mutable std::mutex hardware_io_mutex_;

    std::array<double, 3> angular_velocity_{{0.0, 0.0, 0.0}};
    std::array<double, 3> projected_gravity_{{0.0, 0.0, -1.0}};
    double imu_received_monotonic_seconds_{0.0};  // 由 imu_mutex_ 保护。
    mutable std::atomic<double> fallen_since_{0.0};
    mutable std::atomic<double> upright_since_{0.0};
    double handstand_entry_since_{0.0};
    JointArray joint_position_{};
    JointArray joint_velocity_{};
    JointFeedbackInfo joint_feedback_info_{};  // 与 q/dq 属于同一快照，由 joint_mutex_ 保护。
    JointArray target_{};
    std::uint64_t target_generation_{0U};
    double target_updated_at_{0.0};
    JointArray hold_target_{};
    quadruped_fsm::VelocityCommand joystick_command_{};
    bool joystick_neutral_{false};
    quadruped_fsm::VelocityCommand external_command_{};
    rclcpp::Time joystick_command_updated_at_;
    rclcpp::Time external_command_updated_at_;
    rclcpp::Time initialized_at_;
    rclcpp::Time trajectory_started_at_;
    quadruped_fsm::PoseTarget trajectory_target_{quadruped_fsm::PoseTarget::NONE};

    quadruped_policy::Action last_action_{};
    double policy_elapsed_seconds_{0.0};
    std::uint64_t policy_context_generation_{0U};
    PolicyFeedbackTiming policy_feedback_timing_{};  // 仅由 RL 线程访问。

    rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr sub_imu_;
    rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr sub_depth_;
    rclcpp::Subscription<sim2real_msg::msg::Joy>::SharedPtr sub_joy_;
    rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr sub_cmd_;
    rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr pub_state_;
    rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr pub_target_;
    std::thread pd_thread_;
    std::thread rl_thread_;
    std::thread flip_thread_;
    std::thread monitor_thread_;
    std::thread log_thread_;
};

}  // 命名空间结束：quadruped_deploy

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    auto nh = std::make_shared<rclcpp::Node>("quadruped_deploy_node");
    int result = 0;
    try {
        quadruped_deploy::DeployNode node(nh);
        if (!node.init()) {
            RCLCPP_ERROR(nh->get_logger(), "quadruped_deploy_node initialization failed");
            result = 1;
        } else {
            node.start();
            rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions(), 2);
            executor.add_node(nh);
            executor.spin();
            node.stop();
        }
    } catch (const std::exception& error) {
        RCLCPP_ERROR(nh->get_logger(), "Deployment failed: %s", error.what());
        result = 1;
    }
    rclcpp::shutdown();
    return result;
}

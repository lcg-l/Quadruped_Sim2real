#ifndef QUADRUPED_FSM_FSM_TYPES_H
#define QUADRUPED_FSM_FSM_TYPES_H

#include <array>
#include <cstddef>
#include <cstdint>

namespace quadruped_fsm
{

constexpr std::size_t kNumJoints = 12U;
using JointArray = std::array<double, kNumJoints>;

enum class ControlState : std::uint8_t
{
    PRONE_DISABLED = 0U,
    PRONE_ENABLED = 1U,
    STANDING_UP = 2U,
    STAND_HOLD = 3U,
    RL_ACTIVE = 4U,
    LYING_DOWN = 5U,
    FAULT_STOP = 6U,
};

enum class ControlEvent : std::uint8_t
{
    NONE = 0U,
    ENABLE_REQUEST = 1U,
    DISABLE_REQUEST = 2U,
    TOGGLE_STAND_REQUEST = 3U,
    TOGGLE_RL_REQUEST = 4U,
    EMERGENCY_STOP = 5U,
    HARDWARE_FAULT = 6U,

    // Reference-project operator semantics.  These are deliberately kept
    // separate from the legacy events above so the public FSM API remains
    // source-compatible with the safety tests and non-ROS callers.
    STAND_REQUEST = 7U,
    SIT_REQUEST = 8U,
    TOGGLE_RUN_REQUEST = 9U,
};

enum class PoseTarget : std::uint8_t
{
    NONE = 0U,
    STAND = 1U,
    PRONE = 2U,
};

// A transport-neutral snapshot of the sim2real_msg/Joy message.  Trigger
// thresholding is intentionally done by the ROS adapter; the FSM package
// receives debounced logical trigger states.
struct JoystickSnapshot
{
    bool lt_pressed{false};
    bool rt_pressed{false};
    bool start_pressed{false};
    bool back_pressed{false};
    bool lb_pressed{false};
    bool rb_pressed{false};
    bool a_pressed{false};
    bool b_pressed{false};
    bool center_pressed{false};

    // Axes are normalized to [-1, 1].  Positive vertical is the configured
    // positive vel_x direction; adapters may invert an axis in JoystickConfig.
    double left_x{0.0};
    double left_y{0.0};
    double right_x{0.0};
};

struct JoystickConfig
{
    double deadzone{0.10};
    double vel_x_limit{1.0};
    double vel_y_limit{1.0};
    double ang_limit{1.0};
    bool invert_vel_x{false};
    bool invert_vel_y{false};
    bool invert_ang{false};
};

struct VelocityCommand
{
    double vel_x{0.0};
    double vel_y{0.0};
    double ang{0.0};
};

// Inputs consumed by the state machine.  The deployment node owns the
// health monitors and supplies a snapshot; the FSM never reads hardware.
struct FsmInput
{
    bool motor_feedback_healthy{true};
    bool imu_healthy{true};
    bool interpolation_finished{false};
    bool joystick_fresh{true};
    bool joystick_neutral{true};
    bool actuation_permitted{true};
};

// Output flags are edge/action requests for the deployment coordinator,
// except accept_policy_action and zero_velocity, which are level gates.
// request_hardware_stop and zero_velocity_command are compatibility aliases
// kept synchronized with request_stop and zero_velocity.
struct FsmOutput
{
    ControlState state{ControlState::PRONE_DISABLED};
    bool state_changed{false};

    bool request_hardware_enable{false};
    bool request_stop{false};
    bool request_hardware_stop{false};
    bool reset_policy_context{false};
    bool accept_policy_action{false};
    bool zero_velocity{true};
    bool zero_velocity_command{true};

    bool start_pose_interpolation{false};
    bool capture_current_pose{false};
    PoseTarget pose_target{PoseTarget::NONE};

    // A joystick timeout is recoverable only after a fresh frame with every
    // motion/arming control released.  This flag is a level indication for
    // diagnostics; it never enables hardware by itself.
    bool joystick_rearm_required{false};

    std::uint64_t generation{0U};
};

const char* controlStateName(ControlState state) noexcept;
const char* controlEventName(ControlEvent event) noexcept;
const char* poseTargetName(PoseTarget target) noexcept;

}  // namespace quadruped_fsm

#endif  // QUADRUPED_FSM_FSM_TYPES_H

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
    FLIP_ACTIVE = 7U,
    GET_UP_ACTIVE = 10U,
    HANDSTAND_ACTIVE = 11U,
    INVERTED_ACTIVE = 12U,
    ROLL_LEFT_ACTIVE = 13U,
    ROLL_RIGHT_ACTIVE = 14U,
};

/**
 * @brief	判断状态是否由部署节点的关节策略循环控制。
 * @param[in]	state 要检查的状态。
 * @return	该状态使用常规关节策略循环时为真。
 */
constexpr bool usesPolicy(const ControlState state) noexcept
{
    return state == ControlState::RL_ACTIVE || state == ControlState::GET_UP_ACTIVE ||
           state == ControlState::HANDSTAND_ACTIVE || state == ControlState::INVERTED_ACTIVE ||
           state == ControlState::ROLL_LEFT_ACTIVE || state == ControlState::ROLL_RIGHT_ACTIVE;
}

enum class ControlEvent : std::uint8_t
{
    NONE = 0U,
    NORMAL_STOP_REQUEST = 2U,
    EMERGENCY_STOP = 5U,
    HARDWARE_FAULT = 6U,

    START_REQUEST = 7U,
    RB_REQUEST = 8U,
    LB_REQUEST = 9U,
    FRONT_FLIP_REQUEST = 10U,
    LEFT_FLIP_REQUEST = 11U,
    RIGHT_FLIP_REQUEST = 12U,
    BACK_FLIP_REQUEST = 13U,
    HANDSTAND_TOGGLE = 14U,
    INVERTED_TOGGLE = 15U,
};

enum class FlipMotion : std::uint8_t { NONE, FRONT, LEFT, RIGHT, BACK };

enum class PoseTarget : std::uint8_t
{
    NONE = 0U,
    STAND = 1U,
    PRONE = 2U,
};

// 与传输无关的 sim2real_msg/Joy 消息快照。扳机阈值处理由 ROS 适配器完成；FSM 接收去抖后的逻辑扳机状态。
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
    bool x_pressed{false};
    bool y_pressed{false};
    bool center_pressed{false};

    // 轴归一化到 [-1, 1]。纵轴正方向对应配置的 vel_x 正方向；适配器可通过 JoystickConfig 反转轴。
    double left_x{0.0};
    double left_y{0.0};
    double right_x{0.0};
};

struct JoystickConfig
{
    double deadzone{0.10};
    bool handstand_enabled{false};
    bool inverted_enabled{false};
    // Legacy symmetric limits remain supported for older callers.
    double vel_x_limit{1.0};
    double vel_y_limit{1.0};
    double ang_limit{1.0};
    double vel_x_min{-1.0};
    double vel_x_max{1.0};
    double vel_y_min{-1.0};
    double vel_y_max{1.0};
    double ang_min{-1.0};
    double ang_max{1.0};
    bool use_asymmetric_limits{false};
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

// 状态机输入。部署节点维护健康监控并提供快照；FSM 不直接读取硬件。
struct FsmInput
{
    bool motor_feedback_healthy{true};
    bool imu_healthy{true};
    bool interpolation_finished{false};
    bool joystick_fresh{true};
    bool actuation_permitted{true};
    // 当前 locomotion 指令是否超过策略自身的移动阈值。
    bool locomotion_requested{false};
    bool flip_permitted{false};
    bool flip_pose_safe{false};
    bool flip_prepare_permitted{false};
    bool flip_start_permitted{false};
    double monotonic_seconds{0.0};
    double flip_final_sent_at{0.0};
    bool flip_execution_expired{false};
    bool trot_permitted{true};
    bool roll_left_permitted{false};
    bool roll_right_permitted{false};
    bool roll_start_permitted{false};
    double roll_final_sent_at{0.0};
    bool roll_execution_expired{false};
    bool get_up_permitted{false};
    bool handstand_permitted{false};
    bool handstand_entry_ready{false};
    bool inverted_permitted{false};
    bool inverted_entry_ready{false};
    bool robot_fallen{false};
    bool robot_upright{false};
};

// 输出标志通常表示交给部署协调器的边沿或动作请求；accept_policy_action 和 zero_velocity 则是持续状态门控。
struct FsmOutput
{
    ControlState state{ControlState::PRONE_DISABLED};
    bool state_changed{false};

    FlipMotion flip_motion{FlipMotion::NONE};
    bool request_stop{false};
    bool reset_policy_context{false};
    bool accept_policy_action{false};
    bool zero_velocity{true};
    bool flip_motion_running{false};
    bool flip_motion_finished{false};
    bool flip_request_expired{false};
    const char* flip_fault_reason{nullptr};

    bool start_pose_interpolation{false};
    PoseTarget pose_target{PoseTarget::NONE};

    std::uint64_t generation{0U};
};

const char* controlStateName(ControlState state) noexcept;
const char* controlEventName(ControlEvent event) noexcept;
const char* poseTargetName(PoseTarget target) noexcept;

}  // 命名空间结束：quadruped_fsm

#endif  // 头文件保护结束：QUADRUPED_FSM_FSM_TYPES_H。

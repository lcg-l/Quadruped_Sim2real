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

// 单个配置电机的纯值启动诊断。connected 表示近期收到状态响应，不代表无故障，也不代表允许带电驱动。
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
    std::array<bool, 256U> allowed_feedback_modes{};
    double max_kp{0.0};
    double max_kd{0.0};
    double max_target_position_error{0.0};
    double feedback_joint_limit_margin{0.0};
    bool feedback_mode_verified{false};
    bool reference_project_compatibility{false};
};

// 部署节点独占此适配器和 livelybot_serial::robot 实例。只公开控制器需要的位置、速度反馈和目标、停止操作；状态机和策略代码不直接访问 SDK。
class RobotBackend
{
public:
    explicit RobotBackend(const RobotBackendConfig& config, const rclcpp::Node::SharedPtr& node);
    ~RobotBackend() = default;

    RobotBackend(const RobotBackend&) = delete;
    RobotBackend& operator=(const RobotBackend&) = delete;

    bool initialize(std::string* error = nullptr);
    bool initialized() const noexcept { return robot_ != nullptr; }
    std::size_t motorCount() const noexcept;

    // 向传输层请求新状态响应，并返回逐电机连接快照。此接口仅用于诊断；调用者报告失败，在接受使能请求前仍需正常安全监控判定。
    bool readMotorConnectionStatus(double now_seconds,
                                   double freshness_timeout_seconds,
                                   std::vector<MotorConnectionStatus>& status,
                                   std::string* error = nullptr);

    // 轮询电机控制器获取新状态帧。SDK 缓存反馈，单纯读取缓存不会请求新帧。sent 仅确认传输写入，不确认已收到新反馈。
    MotorFeedbackQueryResult requestMotorFeedback(std::string* error = nullptr);

    bool readJointState(JointArray& position,
                        JointArray& velocity,
                        std::string* error = nullptr,
                        JointFeedbackInfo* feedback_info = nullptr);

    bool sendTargets(const JointArray& target,
                     const JointArray& kp,
                     const JointArray& kd,
                     std::string* error = nullptr);

    // 返回前发送 MODE_STOP 并排空 UART 输出队列；这是部署使用的唯一紧急停止和失能路径。另提供动作专用增益及 Stage_Wise 力矩—转速包络。
    bool sendFlipTargets(const JointArray& target, const JointArray& kp,
                         const JointArray& kd, double torque_cap,
                         std::string* error = nullptr);

    /**
     * @brief	发送四方向空翻 Tracking 策略的关节目标，不施加关节位置限位
     * @param[in]	target 策略输出的关节目标位置
     * @param[in]	kp 关节位置增益
     * @param[in]	kd 关节速度增益
     * @param[in]	torque_limit 关节力矩绝对值上限，单位 Nm
     * @param[out]	error 失败时写入错误信息，可为空
     * @return	发送成功返回 true，否则返回 false
     */
    bool sendTrackingTargets(const JointArray& target, const JointArray& kp,
                             const JointArray& kd, double torque_limit,
                             std::string* error = nullptr);

    /**
     * @brief	发送 GET_UP 策略关节目标，不施加关节位置限位
     * @param[in]	target GET_UP 策略输出的关节目标位置
     * @param[in]	kp 关节位置增益
     * @param[in]	kd 关节速度增益
     * @param[out]	error 失败时写入错误信息，可为空
     * @return	发送成功返回 true，否则返回 false
     */
    bool sendGetUpTargets(const JointArray& target, const JointArray& kp,
                          const JointArray& kd,
                          std::string* error = nullptr);

    bool stopAndFlush(unsigned int repetitions = 3U);

    bool feedbackHealthy(double now_seconds,
                         double timeout_seconds,
                         double position_threshold,
                         double velocity_threshold,
                         std::string* error = nullptr);

private:
    bool sendTargetsImpl(const JointArray& target, const JointArray& kp,
                         const JointArray& kd, double torque_cap, bool flip,
                         bool tracking, bool get_up,
                         std::string* error);

    static bool finiteArray(const JointArray& values) noexcept;

    RobotBackendConfig config_{};
    rclcpp::Node::SharedPtr node_;
    std::shared_ptr<livelybot_serial::robot> robot_;
};

}  // 命名空间结束：quadruped_deploy

#endif  // 头文件保护结束：QUADRUPED_DEPLOY_ROBOT_BACKEND_H_。

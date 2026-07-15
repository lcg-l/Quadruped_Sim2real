// quadruped_deploy_node.cpp
//
// 四足机器人独立部署节点（HTDW-4438 + HIMloco RKNN 策略）
// 设计参考: deploy_mujoco/deploy_galileo_keyboard.py
//
// 数据流:
//   IMU -> /imu/data
//   Joy -> /joy_msg
//   Cmd -> /cmd_vel
//   Motor -> livelybot_serial::robot::Motors[i]->pos_vel_kp_kd(...)
//
// 状态机 (本节点内部):
//   IDLE   : 不输出 PD（电机 0 电流），等待手柄指令
//   STAND  : 平滑插值到 default_angles（持续 stand_duration 秒）
//   RUN    : 调用 RKNN 进行策略推理，跟随 /cmd_vel
//   SIT    : 平滑插值到 sit_angles（持续 sit_duration 秒）
//   ACTION       : 执行独占关键帧动作，当前为四足跳跃
//   STAIR_ACTION : X/Y 各自执行一对腿的逐关节上台阶动作
//
// 手柄按键 (LT+RT 作为安全锁):
//   LT+RT + start  => STAND
//   LT+RT + lb     => 切换 STAND <-> RUN，进入 RUN 时默认 policy1
//   LT+RT + rb     => SIT
//   LT+RT + a      => RUN 静止时执行向前跳跃，完成后返回 RUN
//   b              => RUN 中切换 policy1 <-> policy2
//   x              => RUN 静止时依次抬左前/右前腿并搭在台阶上
//   y              => RUN 低速时前腿趴低失能、两条后腿同步上台阶
//   center         => 紧急停止 (回到 IDLE, 0 电流)
//
// 电气零位 == 训练 default_angles 站立姿态 (已通过电机 set_zero 校准)
// 为了支持“不改电气零位, 仅通过软件偏移修改 action=0 对应姿态”,
// 这里把“电气零位对应 URDF 角度”与“策略 action=0 的默认角度”解耦:
//   urdf_q   = m.q * direction + motor_zero_angles
//   m.target = (urdf_target - motor_zero_angles) * direction
//   obs.qj   = (urdf_q - default_angles) * scale
//   obs.dqj  = m.dq * direction * scale

#include <ros/ros.h>
#include <ros/package.h>
#include <sensor_msgs/Imu.h>
#include <sensor_msgs/JointState.h>
#include <geometry_msgs/Twist.h>
#include <std_msgs/Float32.h>
#include <sim2real_msg/Joy.h>

#include <livelybot_serial/hardware/robot.h>
#include <rknn_api.h>
#include <actions/quadruped_jump.h>
#include <actions/quadruped_stair_step.h>

#include <Eigen/Dense>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstring>
#include <fstream>
#include <memory>
#include <mutex>
#include <shared_mutex>
#include <string>
#include <thread>
#include <vector>

namespace qd
{

enum class State : int
{
    IDLE = 0,
    STAND = 1,
    RUN = 2,
    SIT = 3,
    ACTION = 4,
    STAIR_ACTION = 5,
};

enum class Policy : int
{
    POLICY1 = 0,
    POLICY2 = 1,
};

static const char* stateName(State s)
{
    switch (s) {
        case State::IDLE:  return "IDLE";
        case State::STAND: return "STAND";
        case State::RUN:   return "RUN";
        case State::SIT:   return "SIT";
        case State::ACTION:return "ACTION";
        case State::STAIR_ACTION: return "STAIR_ACTION";
    }
    return "?";
}

static const char* policyName(Policy policy)
{
    switch (policy) {
        case Policy::POLICY1: return "policy1";
        case Policy::POLICY2: return "policy2";
    }
    return "?";
}

struct DynamicPdCfg
{
    bool enabled{false};

    double kp_scale_min{0.70};
    double kp_scale_max{1.30};
    double kd_scale_min{0.80};
    double kd_scale_max{1.80};

    double position_error_ref_scale{1.0};
    double velocity_ref_scale{1.0};
    double action_delta_ref_scale{1.0};

    double kp_error_gain{0.25};
    double kp_velocity_gain{0.20};
    double kp_action_delta_gain{0.15};
    double kd_error_gain{0.15};
    double kd_velocity_gain{0.40};
    double kd_action_delta_gain{0.30};

    double filter_alpha{0.20};
    double filter_time_constant_s{-1.0};

    double max_velocity{9.5};
    double hip_reduction{1.0};

    void loadFromRos(ros::NodeHandle& nh)
    {
        nh.param("dynamic_pd/enabled", enabled, enabled);
        nh.param("dynamic_pd/kp_scale_min", kp_scale_min, kp_scale_min);
        nh.param("dynamic_pd/kp_scale_max", kp_scale_max, kp_scale_max);
        nh.param("dynamic_pd/kd_scale_min", kd_scale_min, kd_scale_min);
        nh.param("dynamic_pd/kd_scale_max", kd_scale_max, kd_scale_max);
        nh.param("dynamic_pd/position_error_ref_scale", position_error_ref_scale, position_error_ref_scale);
        nh.param("dynamic_pd/velocity_ref_scale", velocity_ref_scale, velocity_ref_scale);
        nh.param("dynamic_pd/action_delta_ref_scale", action_delta_ref_scale, action_delta_ref_scale);
        nh.param("dynamic_pd/kp_error_gain", kp_error_gain, kp_error_gain);
        nh.param("dynamic_pd/kp_velocity_gain", kp_velocity_gain, kp_velocity_gain);
        nh.param("dynamic_pd/kp_action_delta_gain", kp_action_delta_gain, kp_action_delta_gain);
        nh.param("dynamic_pd/kd_error_gain", kd_error_gain, kd_error_gain);
        nh.param("dynamic_pd/kd_velocity_gain", kd_velocity_gain, kd_velocity_gain);
        nh.param("dynamic_pd/kd_action_delta_gain", kd_action_delta_gain, kd_action_delta_gain);
        nh.param("dynamic_pd/filter_alpha", filter_alpha, filter_alpha);
        nh.param("dynamic_pd/filter_time_constant_s", filter_time_constant_s, filter_time_constant_s);
        nh.param("dynamic_pd/max_velocity", max_velocity, max_velocity);
        nh.param("dynamic_pd/hip_reduction", hip_reduction, hip_reduction);
    }
};

struct MotorProtectionCfg
{
    bool enabled{true};
    double timeout_sec{0.15};
    double position_threshold{50.0};
    double velocity_threshold{100.0};
    double startup_grace_sec{1.0};

    void loadFromRos(ros::NodeHandle& nh)
    {
        nh.param("motor_protection/enabled", enabled, enabled);
        nh.param("motor_protection/timeout_sec", timeout_sec, timeout_sec);
        nh.param("motor_protection/position_threshold", position_threshold, position_threshold);
        nh.param("motor_protection/velocity_threshold", velocity_threshold, velocity_threshold);
        nh.param("motor_protection/startup_grace_sec", startup_grace_sec, startup_grace_sec);
        timeout_sec = std::max(0.01, timeout_sec);
        position_threshold = std::max(1.0, position_threshold);
        velocity_threshold = std::max(1.0, velocity_threshold);
        startup_grace_sec = std::max(0.0, startup_grace_sec);
    }
};

struct Cfg
{
    int                 num_actions{12};
    int                 num_one_step_obs{45};
    int                 frame_stack{6};
    int                 num_obs{270};

    std::vector<int>    direction;         // size = num_actions
    std::vector<double> default_angles;    // 策略 action=0 对应的 URDF 角度
    std::vector<double> motor_zero_angles; // 电机 m.q=0 对应的 URDF 角度
    std::vector<double> sit_angles;
    std::vector<double> kp;              // RUN 状态 PD 基准
    std::vector<double> kd;
    std::vector<double> joint_damping;   // MuJoCo passive damping mirrored as torque feed-forward
    std::vector<double> joint_frictionloss;
    std::vector<double> stand_kp;        // STAND 单独 PD
    std::vector<double> stand_kd;
    std::vector<double> sit_kp;          // SIT 单独 PD
    std::vector<double> sit_kd;
    std::vector<double> joint_lower;      // URDF 限位
    std::vector<double> joint_upper;

    double lin_vel_scale{2.0};
    double ang_vel_scale{0.25};
    double dof_pos_scale{1.0};
    double dof_vel_scale{0.05};
    double action_scale{0.25};
    std::vector<double> cmd_scale;        // size 3

    double clip_obs{100.0};
    double clip_action{0.5};

    double pd_hz{1000.0};
    double rl_hz{50.0};

    double cmd_vx_max{1.0};
    double cmd_vy_max{0.7};
    double cmd_wz_max{2.0};

    double stand_duration{3.0};
    double sit_duration{3.0};

    DynamicPdCfg dynamic_pd;
    MotorProtectionCfg motor_protection;
    actions::QuadrupedJumpConfig jump;
    actions::QuadrupedStairStepConfig stair_step;

    std::string policy1_path_full;
    std::string policy2_path_full;

    bool loadFromRos(ros::NodeHandle& nh)
    {
        bool ok = true;
        ok &= nh.getParam("num_actions",      num_actions);
        ok &= nh.getParam("num_one_step_obs", num_one_step_obs);
        ok &= nh.getParam("frame_stack",      frame_stack);
        ok &= nh.getParam("num_obs",          num_obs);

        ok &= nh.getParam("direction",        direction);
        ok &= nh.getParam("default_angles",   default_angles);
        if (!nh.getParam("motor_zero_angles", motor_zero_angles)) {
            motor_zero_angles = default_angles;
        }
        ok &= nh.getParam("sit_angles",       sit_angles);
        ok &= nh.getParam("kp",               kp);
        ok &= nh.getParam("kd",               kd);
        if (!nh.getParam("joint_damping", joint_damping)) {
            joint_damping.assign(num_actions, 0.0);
        }
        if (!nh.getParam("joint_frictionloss", joint_frictionloss)) {
            joint_frictionloss.assign(num_actions, 0.0);
        }
        if (!nh.getParam("stand_kp", stand_kp) &&
            !nh.getParam("stand_sit_kp", stand_kp)) {
            stand_kp = kp;
        }
        if (!nh.getParam("stand_kd", stand_kd) &&
            !nh.getParam("stand_sit_kd", stand_kd)) {
            stand_kd = kd;
        }
        if (!nh.getParam("sit_kp", sit_kp) &&
            !nh.getParam("stand_sit_kp", sit_kp)) {
            sit_kp = stand_kp;
        }
        if (!nh.getParam("sit_kd", sit_kd) &&
            !nh.getParam("stand_sit_kd", sit_kd)) {
            sit_kd = stand_kd;
        }
        ok &= nh.getParam("joint_lower",      joint_lower);
        ok &= nh.getParam("joint_upper",      joint_upper);

        nh.param("lin_vel_scale",   lin_vel_scale,   2.0);
        nh.param("ang_vel_scale",   ang_vel_scale,   0.25);
        nh.param("dof_pos_scale",   dof_pos_scale,   1.0);
        nh.param("dof_vel_scale",   dof_vel_scale,   0.05);
        nh.param("action_scale",    action_scale,    0.25);
        ok &= nh.getParam("cmd_scale",        cmd_scale);

        nh.param("clip_obs",        clip_obs,        100.0);
        nh.param("clip_action",     clip_action,     0.5);
        nh.param("pd_hz",           pd_hz,           1000.0);
        nh.param("rl_hz",           rl_hz,           50.0);
        nh.param("cmd_vx_max",      cmd_vx_max,      1.0);
        nh.param("cmd_vy_max",      cmd_vy_max,      0.7);
        nh.param("cmd_wz_max",      cmd_wz_max,      2.0);
        nh.param("stand_duration",  stand_duration,  3.0);
        nh.param("sit_duration",    sit_duration,    3.0);

        dynamic_pd.loadFromRos(nh);
        motor_protection.loadFromRos(nh);

        nh.param("actions/jump/enabled", jump.enabled, jump.enabled);
        nh.param("actions/jump/hip_abduction", jump.hip_abduction, jump.hip_abduction);
        nh.param("actions/jump/front_crouch_thigh", jump.front_crouch_thigh,
                 jump.front_crouch_thigh);
        nh.param("actions/jump/front_crouch_calf", jump.front_crouch_calf,
                 jump.front_crouch_calf);
        nh.param("actions/jump/rear_crouch_thigh", jump.rear_crouch_thigh,
                 jump.rear_crouch_thigh);
        nh.param("actions/jump/rear_crouch_calf", jump.rear_crouch_calf,
                 jump.rear_crouch_calf);
        nh.param("actions/jump/front_extend_thigh", jump.front_extend_thigh,
                 jump.front_extend_thigh);
        nh.param("actions/jump/front_extend_calf", jump.front_extend_calf,
                 jump.front_extend_calf);
        nh.param("actions/jump/rear_extend_thigh", jump.rear_extend_thigh,
                 jump.rear_extend_thigh);
        nh.param("actions/jump/rear_extend_calf", jump.rear_extend_calf,
                 jump.rear_extend_calf);
        nh.param("actions/jump/rear_drive_ratio", jump.rear_drive_ratio,
                 jump.rear_drive_ratio);
        nh.param("actions/jump/tuck_thigh", jump.tuck_thigh, jump.tuck_thigh);
        nh.param("actions/jump/tuck_calf", jump.tuck_calf, jump.tuck_calf);
        nh.param("actions/jump/landing_thigh", jump.landing_thigh, jump.landing_thigh);
        nh.param("actions/jump/landing_calf", jump.landing_calf, jump.landing_calf);
        nh.param("actions/jump/preload_duration", jump.preload_duration_s, jump.preload_duration_s);
        nh.param("actions/jump/rear_drive_duration", jump.rear_drive_duration_s,
                 jump.rear_drive_duration_s);
        nh.param("actions/jump/front_release_duration", jump.front_release_duration_s,
                 jump.front_release_duration_s);
        nh.param("actions/jump/tuck_duration", jump.tuck_duration_s, jump.tuck_duration_s);
        nh.param("actions/jump/landing_duration", jump.landing_duration_s, jump.landing_duration_s);
        nh.param("actions/jump/recover_duration", jump.recover_duration_s, jump.recover_duration_s);
        nh.param("actions/jump/finish_settle_timeout", jump.finish_settle_timeout_s,
                 jump.finish_settle_timeout_s);
        nh.param("actions/jump/thrust_kp_scale", jump.thrust_kp_scale, jump.thrust_kp_scale);
        nh.param("actions/jump/flight_kp_scale", jump.flight_kp_scale, jump.flight_kp_scale);
        nh.param("actions/jump/landing_kd_scale", jump.landing_kd_scale, jump.landing_kd_scale);
        nh.param("actions/jump/max_kp", jump.max_kp, jump.max_kp);
        nh.param("actions/jump/max_kd", jump.max_kd, jump.max_kd);
        nh.param("actions/jump/max_start_command", jump.max_start_command, jump.max_start_command);
        nh.param("actions/jump/max_start_joint_velocity", jump.max_start_joint_velocity,
                 jump.max_start_joint_velocity);
        nh.param("actions/jump/max_start_pose_error", jump.max_start_pose_error,
                 jump.max_start_pose_error);
        nh.param("actions/jump/max_start_tilt", jump.max_start_tilt, jump.max_start_tilt);
        nh.param("actions/jump/max_start_angular_velocity", jump.max_start_angular_velocity,
                 jump.max_start_angular_velocity);
        nh.param("actions/jump/max_imu_age", jump.max_imu_age, jump.max_imu_age);

        nh.param("actions/stair_step/enabled", stair_step.enabled, stair_step.enabled);
        nh.param("actions/stair_step/hip_abduction", stair_step.hip_abduction,
                 stair_step.hip_abduction);
        nh.param("actions/stair_step/support_hip_adduction", stair_step.support_hip_adduction,
                 stair_step.support_hip_adduction);
        nh.param("actions/stair_step/calf_tuck", stair_step.calf_tuck,
                 stair_step.calf_tuck);
        nh.param("actions/stair_step/front_thigh_forward", stair_step.front_thigh_forward,
                 stair_step.front_thigh_forward);
        nh.param("actions/stair_step/rear_thigh_forward", stair_step.rear_thigh_forward,
                 stair_step.rear_thigh_forward);
        nh.param("actions/stair_step/rear_thigh_backward", stair_step.rear_thigh_backward,
                 stair_step.rear_thigh_backward);
        nh.param("actions/stair_step/rear_crouch_front_thigh",
                 stair_step.rear_crouch_front_thigh,
                 stair_step.rear_crouch_front_thigh);
        nh.param("actions/stair_step/rear_crouch_front_calf",
                 stair_step.rear_crouch_front_calf,
                 stair_step.rear_crouch_front_calf);
        nh.param("actions/stair_step/rear_crouch_front_hip_abduction",
                 stair_step.rear_crouch_front_hip_abduction,
                 stair_step.rear_crouch_front_hip_abduction);
        nh.param("actions/stair_step/rear_front_prone_kp_scale",
                 stair_step.rear_front_prone_kp_scale,
                 stair_step.rear_front_prone_kp_scale);
        nh.param("actions/stair_step/rear_front_prone_kd_scale",
                 stair_step.rear_front_prone_kd_scale,
                 stair_step.rear_front_prone_kd_scale);
        nh.param("actions/stair_step/brace_duration", stair_step.brace_duration_s,
                 stair_step.brace_duration_s);
        nh.param("actions/stair_step/support_adduct_duration",
                 stair_step.support_adduct_duration_s,
                 stair_step.support_adduct_duration_s);
        nh.param("actions/stair_step/calf_tuck_duration", stair_step.calf_tuck_duration_s,
                 stair_step.calf_tuck_duration_s);
        nh.param("actions/stair_step/hip_abduct_duration", stair_step.hip_abduct_duration_s,
                 stair_step.hip_abduct_duration_s);
        nh.param("actions/stair_step/thigh_forward_duration", stair_step.thigh_forward_duration_s,
                 stair_step.thigh_forward_duration_s);
        nh.param("actions/stair_step/thigh_hold_duration", stair_step.thigh_hold_duration_s,
                 stair_step.thigh_hold_duration_s);
        nh.param("actions/stair_step/hip_recover_duration", stair_step.hip_recover_duration_s,
                 stair_step.hip_recover_duration_s);
        nh.param("actions/stair_step/support_hip_recover_duration",
                 stair_step.support_hip_recover_duration_s,
                 stair_step.support_hip_recover_duration_s);
        nh.param("actions/stair_step/calf_recover_duration",
                 stair_step.calf_recover_duration_s,
                 stair_step.calf_recover_duration_s);
        nh.param("actions/stair_step/rear_hip_adduction",
                 stair_step.rear_hip_adduction,
                 stair_step.rear_hip_adduction);
        nh.param("actions/stair_step/rear_thigh_backward_duration",
                 stair_step.rear_thigh_backward_duration_s,
                 stair_step.rear_thigh_backward_duration_s);
        nh.param("actions/stair_step/rear_hip_adduct_duration",
                 stair_step.rear_hip_adduct_duration_s,
                 stair_step.rear_hip_adduct_duration_s);
        nh.param("actions/stair_step/rear_front_crouch_abduct_duration",
                 stair_step.rear_front_crouch_abduct_duration_s,
                 stair_step.rear_front_crouch_abduct_duration_s);
        nh.param("actions/stair_step/rear_all_legs_stand_duration",
                 stair_step.rear_all_legs_stand_duration_s,
                 stair_step.rear_all_legs_stand_duration_s);
        nh.param("actions/stair_step/right_leg_motion_duration_scale",
                 stair_step.right_leg_motion_duration_scale,
                 stair_step.right_leg_motion_duration_scale);
        nh.param("actions/stair_step/swing_kp_scale", stair_step.swing_kp_scale,
                 stair_step.swing_kp_scale);
        nh.param("actions/stair_step/swing_kd_scale", stair_step.swing_kd_scale,
                 stair_step.swing_kd_scale);
        nh.param("actions/stair_step/support_kp_scale", stair_step.support_kp_scale,
                 stair_step.support_kp_scale);
        nh.param("actions/stair_step/support_kd_scale", stair_step.support_kd_scale,
                 stair_step.support_kd_scale);
        nh.param("actions/stair_step/max_kp", stair_step.max_kp, stair_step.max_kp);
        nh.param("actions/stair_step/max_kd", stair_step.max_kd, stair_step.max_kd);
        nh.param("actions/stair_step/max_start_command", stair_step.max_start_command,
                 stair_step.max_start_command);
        nh.param("actions/stair_step/max_start_joint_velocity", stair_step.max_start_joint_velocity,
                 stair_step.max_start_joint_velocity);
        nh.param("actions/stair_step/max_start_pose_error", stair_step.max_start_pose_error,
                 stair_step.max_start_pose_error);
        nh.param("actions/stair_step/max_start_pitch", stair_step.max_start_pitch,
                 stair_step.max_start_pitch);
        nh.param("actions/stair_step/max_start_roll", stair_step.max_start_roll,
                 stair_step.max_start_roll);
        nh.param("actions/stair_step/max_start_angular_velocity", stair_step.max_start_angular_velocity,
                 stair_step.max_start_angular_velocity);
        nh.param("actions/stair_step/max_imu_age", stair_step.max_imu_age, stair_step.max_imu_age);

        // policy_path_full is retained as a policy1 fallback for older launch files.
        const bool has_policy1 = nh.getParam("policy1_path_full", policy1_path_full) ||
                                 nh.getParam("policy_path_full", policy1_path_full);
        ok &= has_policy1;
        ok &= nh.getParam("policy2_path_full", policy2_path_full);

        if (!ok) {
            ROS_ERROR("[Cfg] required parameter missing");
            return false;
        }
        if ((int)direction.size() != num_actions ||
            (int)default_angles.size() != num_actions ||
            (int)motor_zero_angles.size() != num_actions ||
            (int)sit_angles.size() != num_actions ||
            (int)kp.size() != num_actions ||
            (int)kd.size() != num_actions ||
            (int)joint_damping.size() != num_actions ||
            (int)joint_frictionloss.size() != num_actions ||
            (int)stand_kp.size() != num_actions ||
            (int)stand_kd.size() != num_actions ||
            (int)sit_kp.size() != num_actions ||
            (int)sit_kd.size() != num_actions ||
            (int)joint_lower.size() != num_actions ||
            (int)joint_upper.size() != num_actions ||
            (int)cmd_scale.size() != 3) {
            ROS_ERROR("[Cfg] vector size mismatch num_actions=%d", num_actions);
            return false;
        }
        return true;
    }
};

}  // namespace qd

namespace qd
{

class RKNNRunner
{
public:
    bool init(const std::string& path, int input_dim, int output_dim)
    {
        std::ifstream f(path, std::ios::binary | std::ios::ate);
        if (!f) { ROS_ERROR("RKNN file open failed: %s", path.c_str()); return false; }
        auto sz = f.tellg();
        f.seekg(0, std::ios::beg);
        std::vector<char> buf(sz);
        f.read(buf.data(), sz);
        int ret = rknn_init(&ctx_, buf.data(), (uint32_t)sz, 0, nullptr);
        if (ret < 0) { ROS_ERROR("rknn_init failed: %d", ret); return false; }
        rknn_input_output_num io;
        ret = rknn_query(ctx_, RKNN_QUERY_IN_OUT_NUM, &io, sizeof(io));
        if (ret < 0) { ROS_ERROR("rknn_query IO failed: %d", ret); return false; }
        ROS_INFO("[RKNN] inputs=%u outputs=%u (expect 1/1)", io.n_input, io.n_output);
        input_dim_ = input_dim;
        output_dim_ = output_dim;
        memset(&in_,  0, sizeof(in_));
        memset(&out_, 0, sizeof(out_));
        in_.index = 0;
        in_.type  = RKNN_TENSOR_FLOAT32;
        in_.fmt   = RKNN_TENSOR_NHWC;
        in_.size  = input_dim_ * sizeof(float);
        in_.pass_through = 0;
        out_.index = 0;
        out_.want_float = 1;
        return true;
    }

    bool run(const float* obs, float* action_out)
    {
        in_.buf = const_cast<float*>(obs);
        int ret = rknn_inputs_set(ctx_, 1, &in_);
        if (ret < 0) { ROS_ERROR_THROTTLE(1, "rknn_inputs_set %d", ret); return false; }
        ret = rknn_run(ctx_, nullptr);
        if (ret < 0) { ROS_ERROR_THROTTLE(1, "rknn_run %d", ret); return false; }
        ret = rknn_outputs_get(ctx_, 1, &out_, nullptr);
        if (ret < 0) { ROS_ERROR_THROTTLE(1, "rknn_outputs_get %d", ret); return false; }
        const float* p = static_cast<const float*>(out_.buf);
        std::memcpy(action_out, p, output_dim_ * sizeof(float));
        rknn_outputs_release(ctx_, 1, &out_);
        return true;
    }

    ~RKNNRunner() { if (ctx_) rknn_destroy(ctx_); }

private:
    rknn_context ctx_{0};
    rknn_input   in_{};
    rknn_output  out_{};
    int input_dim_{0};
    int output_dim_{0};
};

}  // namespace qd

namespace qd
{

class DeployNode
{
public:
    DeployNode(ros::NodeHandle& nh, ros::NodeHandle& nhp)
        : nh_(nh), nhp_(nhp)
    {}

    bool init()
    {
        if (!cfg_.loadFromRos(nhp_)) return false;
        if (!jump_action_.configure(cfg_.jump, cfg_.default_angles,
                                    cfg_.joint_lower, cfg_.joint_upper)) {
            ROS_ERROR("[Action] invalid quadruped jump configuration");
            return false;
        }
        ROS_INFO("[Action] quadruped jump configured, duration=%.2fs, enabled=%s",
                 jump_action_.totalDuration(), cfg_.jump.enabled ? "true" : "false");

        if (!stair_step_action_.configure(cfg_.stair_step, cfg_.default_angles,
                                          cfg_.joint_lower, cfg_.joint_upper)) {
            ROS_ERROR("[Action] invalid quadruped stair step configuration");
            return false;
        }
        ROS_INFO("[Action] stair step configured, front=%.2fs rear=%.2fs enabled=%s",
                 stair_step_action_.frontDuration(), stair_step_action_.rearDuration(),
                 cfg_.stair_step.enabled ? "true" : "false");

        // === 硬件初始化 (livelybot_serial::robot 自动从 rosparam 读取硬件配置) ===
        ROS_INFO("[Deploy] creating livelybot_serial::robot ...");
        robot_ = std::make_shared<livelybot_serial::robot>();
        if ((int)robot_->Motors.size() != cfg_.num_actions) {
            ROS_ERROR("[Deploy] motor count %zu != num_actions %d",
                      robot_->Motors.size(), cfg_.num_actions);
            return false;
        }
        ROS_INFO("[Deploy] %zu motors ready", robot_->Motors.size());

        // === RKNN 加载（预加载两个上下文，切换时不触发磁盘 IO）===
        if (!rknn_policy1_.init(cfg_.policy1_path_full, cfg_.num_obs, cfg_.num_actions)) return false;
        if (!rknn_policy2_.init(cfg_.policy2_path_full, cfg_.num_obs, cfg_.num_actions)) return false;
        ROS_INFO("[Deploy] policy1 loaded: %s", cfg_.policy1_path_full.c_str());
        ROS_INFO("[Deploy] policy2 loaded: %s", cfg_.policy2_path_full.c_str());

        // === 缓冲区分配 ===
        N_ = cfg_.num_actions;
        q_.assign(N_, 0.0);
        dq_.assign(N_, 0.0);
        target_q_.assign(N_, 0.0);   // URDF 坐标系
        last_action_.assign(N_, 0.0f);
        previous_action_.assign(N_, 0.0f);
        obs_.assign(cfg_.num_obs, 0.0f);
        dynamic_kp_scale_.assign(N_, 1.0);
        dynamic_kd_scale_.assign(N_, 1.0);
        dynamic_kp_ = cfg_.kp;
        dynamic_kd_ = cfg_.kd;

        cmd_[0] = cmd_[1] = cmd_[2] = 0.0;
        ang_vel_[0] = ang_vel_[1] = ang_vel_[2] = 0.0;
        gravity_[0] = 0; gravity_[1] = 0; gravity_[2] = -1.0;
        protection_started_at_ = ros::Time::now();

        state_.store((int)State::IDLE);
        active_policy_.store((int)Policy::POLICY1);
        stand_start_q_.assign(N_, 0.0);
        sit_start_q_.assign(N_, 0.0);

        // === ROS 订阅 ===
        sub_imu_  = nh_.subscribe("/imu/data", 1,  &DeployNode::onImu,  this);
        sub_joy_  = nh_.subscribe("/joy_msg", 2,  &DeployNode::onJoy,  this);
        sub_cmd_  = nh_.subscribe("/cmd_vel", 5,  &DeployNode::onCmdVel, this);

        pub_state_ = nh_.advertise<sensor_msgs::JointState>("qd_motor_state", 10);
        pub_target_ = nh_.advertise<sensor_msgs::JointState>("qd_motor_target", 10);

        return true;
    }

    void start()
    {
        running_.store(true);
        pd_thread_ = std::thread(&DeployNode::pdLoop, this);
        rl_thread_ = std::thread(&DeployNode::rlLoop, this);
        log_thread_ = std::thread(&DeployNode::logLoop, this);
        if (cfg_.motor_protection.enabled) {
            motor_monitor_thread_ = std::thread(&DeployNode::motorMonitorLoop, this);
        }
        ROS_INFO("[Deploy] started, initial state = IDLE");
    }

    void stop()
    {
        running_.store(false);
        if (pd_thread_.joinable())  pd_thread_.join();
        if (rl_thread_.joinable())  rl_thread_.join();
        if (log_thread_.joinable()) log_thread_.join();
        if (motor_monitor_thread_.joinable()) motor_monitor_thread_.join();
        // 安全释放电机
        if (robot_) {
            for (auto* m : robot_->Motors) m->stop();
        }
        ROS_INFO("[Deploy] stopped");
    }

private:
    // ===== 回调 =====
    void onImu(const sensor_msgs::Imu::ConstPtr& msg)
    {
        std::lock_guard<std::mutex> lk(imu_mtx_);
        imu_updated_at_ = ros::Time::now();
        ang_vel_[0] = msg->angular_velocity.x;
        ang_vel_[1] = msg->angular_velocity.y;
        ang_vel_[2] = msg->angular_velocity.z;
        // 重力方向: 由四元数算出的"重力在 base 坐标系中的方向(单位向量)"
        // 与 deploy_galileo_keyboard.py::get_gravity_orientation 对齐
        const double qw = msg->orientation.w;
        const double qx = msg->orientation.x;
        const double qy = msg->orientation.y;
        const double qz = msg->orientation.z;
        gravity_[0] = 2.0 * (-qz * qx + qw * qy);
        gravity_[1] = -2.0 * (qz * qy + qw * qx);
        gravity_[2] = 1.0 - 2.0 * (qw * qw + qz * qz);
    }

    void onCmdVel(const geometry_msgs::Twist::ConstPtr& msg)
    {
        std::lock_guard<std::mutex> lk(cmd_mtx_);
        cmd_[0] = std::clamp(msg->linear.x,  -cfg_.cmd_vx_max, cfg_.cmd_vx_max);
        cmd_[1] = std::clamp(msg->linear.y,  -cfg_.cmd_vy_max, cfg_.cmd_vy_max);
        cmd_[2] = std::clamp(msg->angular.z, -cfg_.cmd_wz_max, cfg_.cmd_wz_max);
    }

    void onJoy(const sim2real_msg::Joy::ConstPtr& msg)
    {
        // 紧急停止: center 单独按下
        if (msg->center > 0.5) {
            transitionTo(State::IDLE);
            return;
        }

        const bool a_pressed = msg->a > 0.5;
        if (!a_pressed) a_latch_ = false;

        // X 可在 RUN 低速前蹭时抢占策略，进入独占的上楼梯动作。
        if (msg->x > 0.5 && !x_latch_) {
            x_latch_ = true;
            startFrontStairStepAction();
        } else if (msg->x < 0.5) {
            x_latch_ = false;
        }

        // Y 与 X 独立，也可在 RUN 低速前蹭时抢占策略并启动后腿循环。
        if (msg->y > 0.5 && !y_latch_) {
            y_latch_ = true;
            startRearStairStepAction();
        } else if (msg->y < 0.5) {
            y_latch_ = false;
        }

        // B 不需要安全锁，但仅在 RUN 中生效。使用 latch 只响应按下沿。
        if (msg->b > 0.5 && !b_latch_) {
            b_latch_ = true;
            {
                std::lock_guard<std::mutex> state_lk(state_mtx_);
                if ((State)state_.load() == State::RUN) {
                    const Policy current = (Policy)active_policy_.load();
                    selectPolicy(current == Policy::POLICY1 ? Policy::POLICY2 : Policy::POLICY1);
                } else {
                    ROS_WARN("[Joy] B ignored, policy can only be switched in RUN");
                }
            }
        } else if (msg->b < 0.5) {
            b_latch_ = false;
        }

        const bool lb_pressed = msg->lb > 0.5;
        if (!lb_pressed) lb_latch_ = false;

        // 必须 LT+RT 同时按下作为安全锁
        const bool armed = (msg->lt < -0.5) && (msg->rt < -0.5);
        if (!armed) return;

        // 跳跃必须由 LT+RT+A 的按下沿触发；A 单键不会锁存，也不会启动动作。
        if (a_pressed && !a_latch_) {
            a_latch_ = true;
            startJumpAction();
            return;
        }

        if (msg->start > 0.5) {
            transitionTo(State::STAND);
            return;
        }
        if (msg->rb > 0.5) {
            transitionTo(State::SIT);
            return;
        }
        if (lb_pressed && !lb_latch_) {
            lb_latch_ = true;
            int s = state_.load();
            if (s == (int)State::RUN) {
                transitionTo(State::STAND);
            } else if (s == (int)State::STAND) {
                transitionTo(State::RUN);
            } else {
                ROS_WARN("[Joy] LB ignored, must be in STAND or RUN, current=%s",
                         stateName((State)s));
            }
        }
    }

    void startJumpAction()
    {
        std::lock_guard<std::mutex> state_lk(state_mtx_);
        const State current = (State)state_.load();
        if (!cfg_.jump.enabled) {
            ROS_WARN("[Action] jump ignored, action is disabled");
            return;
        }
        if (current != State::RUN) {
            ROS_WARN("[Action] jump ignored, current state=%s (RUN required)", stateName(current));
            return;
        }
        if (!motor_comm_healthy_.load()) {
            ROS_WARN("[Action] jump ignored, motor feedback unhealthy");
            return;
        }

        double command[3];
        {
            std::lock_guard<std::mutex> cmd_lk(cmd_mtx_);
            std::memcpy(command, cmd_, sizeof(cmd_));
        }
        for (double value : command) {
            if (!std::isfinite(value)) {
                ROS_WARN("[Action] jump ignored, velocity command is invalid");
                return;
            }
        }
        const double max_command = std::max({std::abs(command[0]),
                                             std::abs(command[1]),
                                             std::abs(command[2])});
        if (max_command > cfg_.jump.max_start_command) {
            ROS_WARN("[Action] jump ignored, velocity command %.3f exceeds %.3f",
                     max_command, cfg_.jump.max_start_command);
            return;
        }

        std::vector<double> current_q, current_dq;
        if (!readFreshJointStateForAction(current_q, current_dq)) return;
        if (!checkJumpPosture(current_q, current_dq, "start")) return;
        if (!checkJumpImuSafety("start")) return;

        if (!jump_action_.start(current_q, ros::Time::now().toSec())) {
            ROS_ERROR("[Action] failed to start quadruped jump");
            return;
        }

        jump_return_policy_ = (Policy)active_policy_.load();
        jump_settling_ = false;
        jump_settle_started_at_ = ros::Time(0);
        jump_last_finish_check_ = ros::Time(0);
        {
            std::lock_guard<std::mutex> rl_lk(rl_mtx_);
            policy_generation_.fetch_add(1);
        }
        {
            std::lock_guard<std::mutex> target_lk(target_mtx_);
            target_q_ = current_q;
        }
        jump_phase_ = -1;
        state_generation_.fetch_add(1);
        state_.store((int)State::ACTION);
        ROS_INFO("[FSM] RUN -> ACTION (quadruped_jump)");
    }

    // ===== 状态机切换 =====
    void transitionTo(State target, bool protection_only = false)
    {
        std::lock_guard<std::mutex> state_lk(state_mtx_);
        State cur = (State)state_.load();
        if (cur == target) return;
        if (protection_only && (cur == State::IDLE || cur == State::SIT)) return;
        if ((target == State::STAND || target == State::RUN) &&
            !motor_comm_healthy_.load()) {
            ROS_WARN("[FSM] reject %s -> %s (motor feedback unhealthy)",
                     stateName(cur), stateName(target));
            return;
        }
        // 安全规则:
        //   - RUN 只能从 STAND 进入 (确保腿已就位)
        //   - SIT/STAND/IDLE 任意切换
        if (target == State::RUN && cur != State::STAND) {
            ROS_WARN("[FSM] reject %s -> RUN (must be STAND first)", stateName(cur));
            return;
        }
        if (target == State::RUN && cur == State::STAND) {
            // 允许在 STAND 过程中任意时刻切换到 RUN，无需等待 stand_duration 完成
        }
        if (cur == State::ACTION && target != State::ACTION) {
            jump_action_.cancel();
            jump_phase_ = -1;
            jump_settling_ = false;
            ROS_WARN("[Action] quadruped jump canceled by %s", stateName(target));
        }
        if (cur == State::STAIR_ACTION && target != State::STAIR_ACTION) {
            stair_step_action_.cancel();
            stair_phase_ = -1;
            ROS_WARN("[Action] stair step canceled by %s", stateName(target));
        }
        ROS_INFO("[FSM] %s -> %s", stateName(cur), stateName(target));
        // 进入 STAND/SIT 时记录起始姿态用于插值
        readJointState();
        std::vector<double> current_q;
        {
            std::lock_guard<std::mutex> joint_lk(joint_mtx_);
            current_q = q_;
        }
        if (target == State::STAND) {
            std::lock_guard<std::mutex> lk(traj_mtx_);
            stand_start_q_ = current_q;
            traj_t0_ = ros::Time::now();
        } else if (target == State::SIT) {
            std::lock_guard<std::mutex> lk(traj_mtx_);
            sit_start_q_ = current_q;
            traj_t0_ = ros::Time::now();
        }
        if (target == State::RUN) {
            // 每次进入 RUN 都从 policy1 开始，并清空上一轮策略历史。
            selectPolicy(Policy::POLICY1, true, true);
            resetDynamicPd();
        }
        if (cur == State::RUN && target != State::RUN) {
            std::lock_guard<std::mutex> rl_lk(rl_mtx_);
            policy_generation_.fetch_add(1);
            state_generation_.fetch_add(1);
            state_.store((int)target);
        } else {
            state_generation_.fetch_add(1);
            state_.store((int)target);
        }
    }

    // Caller holds state_mtx_, so policy changes cannot race main FSM transitions.
    void selectPolicy(Policy target, bool reset_history = false, bool reset_target = false)
    {
        const Policy current = (Policy)active_policy_.load();
        if (current == target && !reset_history) return;

        // 与 RL 结果提交使用相同的加锁顺序，确保旧策略的在途结果不会覆盖新状态。
        {
            std::lock_guard<std::mutex> rl_lk(rl_mtx_);
            active_policy_.store((int)target);
            policy_generation_.fetch_add(1);
            if (reset_history) {
                std::fill(last_action_.begin(), last_action_.end(), 0.0f);
                std::fill(previous_action_.begin(), previous_action_.end(), 0.0f);
                std::fill(obs_.begin(), obs_.end(), 0.0f);
            }
            if (reset_target) {
                std::lock_guard<std::mutex> target_lk(target_mtx_);
                target_q_ = cfg_.default_angles;
            }
        }

        if (current != target) {
            ROS_INFO("[PolicyFSM] %s -> %s", policyName(current), policyName(target));
        } else {
            ROS_INFO("[PolicyFSM] reset %s", policyName(target));
        }
    }

    void finishJumpAction()
    {
        std::lock_guard<std::mutex> state_lk(state_mtx_);
        if ((State)state_.load() != State::ACTION || jump_action_.isActive()) return;

        const ros::Time now = ros::Time::now();
        if (!jump_settling_) {
            jump_settling_ = true;
            jump_settle_started_at_ = now;
            jump_last_finish_check_ = ros::Time(0);
            ROS_INFO("[Action] jump trajectory complete, waiting for landing to settle");
        }
        if (!jump_last_finish_check_.isZero() &&
            (now - jump_last_finish_check_).toSec() < 0.05) {
            return;
        }
        jump_last_finish_check_ = now;

        std::vector<double> current_q, current_dq;
        if (!motor_comm_healthy_.load() ||
            !readFreshJointStateForAction(current_q, current_dq)) {
            if (current_q.size() != (std::size_t)N_) current_q = cfg_.default_angles;
            {
                std::lock_guard<std::mutex> traj_lk(traj_mtx_);
                sit_start_q_ = current_q;
                traj_t0_ = ros::Time::now();
            }
            jump_phase_ = -1;
            jump_settling_ = false;
            state_generation_.fetch_add(1);
            state_.store((int)State::SIT);
            ROS_ERROR("[Action] jump completed with unhealthy feedback, ACTION -> SIT");
            return;
        }

        const bool posture_settled = checkJumpPosture(current_q, current_dq, "finish");
        bool imu_feedback_valid = false;
        const bool imu_settled = checkJumpImuSafety("finish", &imu_feedback_valid);
        const double settle_elapsed = (now - jump_settle_started_at_).toSec();
        const bool settle_timeout = settle_elapsed >= cfg_.jump.finish_settle_timeout_s;
        if ((!posture_settled || !imu_settled) && !settle_timeout) {
            ROS_WARN_THROTTLE(0.5,
                              "[Action] waiting for landing stability %.2f/%.2fs",
                              settle_elapsed, cfg_.jump.finish_settle_timeout_s);
            return;
        }
        if (!imu_feedback_valid) {
            {
                std::lock_guard<std::mutex> traj_lk(traj_mtx_);
                sit_start_q_ = current_q;
                traj_t0_ = now;
            }
            jump_phase_ = -1;
            jump_settling_ = false;
            state_generation_.fetch_add(1);
            state_.store((int)State::SIT);
            ROS_ERROR("[Action] landing settle timeout with invalid IMU feedback, ACTION -> SIT");
            return;
        }
        if (!posture_settled || !imu_settled) {
            ROS_WARN("[Action] landing settle timeout after %.2fs; motor and IMU feedback "
                     "are healthy, "
                     "forcing ACTION -> RUN", settle_elapsed);
        }

        const Policy return_policy = jump_return_policy_;
        selectPolicy(return_policy, true, true);
        resetDynamicPd();
        jump_phase_ = -1;
        jump_settling_ = false;
        state_generation_.fetch_add(1);
        state_.store((int)State::RUN);
        ROS_INFO("[FSM] ACTION -> RUN, resumed %s", policyName(return_policy));
    }

    void startFrontStairStepAction()
    {
        std::lock_guard<std::mutex> state_lk(state_mtx_);
        const State current = (State)state_.load();
        if (!cfg_.stair_step.enabled) {
            ROS_WARN("[Action] stair step ignored, action is disabled");
            return;
        }
        if (current != State::RUN) {
            ROS_WARN("[Action] front stair step ignored, current state=%s (RUN required)",
                     stateName(current));
            return;
        }
        if (!motor_comm_healthy_.load()) {
            ROS_WARN("[Action] front stair step ignored, motor feedback unhealthy");
            return;
        }
        if (!checkStairStepCommand("front start")) return;

        std::vector<double> current_q, current_dq;
        if (!readFreshJointStateForAction(current_q, current_dq)) return;
        if (!checkStairStepPosture(current_q, current_dq, cfg_.default_angles,
                                   "front start")) return;
        if (!checkStairStepImuSafety("front start")) return;

        if (!stair_step_action_.startFront(current_q, ros::Time::now().toSec())) {
            ROS_ERROR("[Action] failed to start front stair step");
            return;
        }

        stair_return_policy_ = (Policy)active_policy_.load();
        {
            std::lock_guard<std::mutex> rl_lk(rl_mtx_);
            policy_generation_.fetch_add(1);
        }
        {
            std::lock_guard<std::mutex> target_lk(target_mtx_);
            target_q_ = current_q;
        }
        stair_phase_ = -1;
        state_generation_.fetch_add(1);
        state_.store((int)State::STAIR_ACTION);
        ROS_INFO("[FSM] RUN -> STAIR_ACTION (front left -> front right); "
                 "policy output preempted");
    }

    void startRearStairStepAction()
    {
        std::lock_guard<std::mutex> state_lk(state_mtx_);
        const State current = (State)state_.load();
        if (!cfg_.stair_step.enabled) {
            ROS_WARN("[Action] stair step ignored, action is disabled");
            return;
        }
        if (current != State::RUN) {
            ROS_WARN("[Action] rear stair step ignored, current state=%s (RUN required)",
                     stateName(current));
            return;
        }
        if (!motor_comm_healthy_.load()) {
            ROS_WARN("[Action] rear stair step ignored, motor feedback unhealthy");
            return;
        }
        if (!checkStairStepCommand("rear start")) return;

        std::vector<double> current_q, current_dq;
        if (!readFreshJointStateForAction(current_q, current_dq)) return;
        if (!checkStairStepPosture(current_q, current_dq, cfg_.default_angles,
                                   "rear start")) return;
        if (!checkStairStepImuSafety("rear start")) return;

        if (!stair_step_action_.startRear(current_q, ros::Time::now().toSec())) {
            ROS_ERROR("[Action] failed to start rear stair step");
            return;
        }

        stair_return_policy_ = (Policy)active_policy_.load();
        {
            std::lock_guard<std::mutex> rl_lk(rl_mtx_);
            policy_generation_.fetch_add(1);
        }
        {
            std::lock_guard<std::mutex> target_lk(target_mtx_);
            target_q_ = current_q;
        }
        stair_phase_ = -1;
        state_generation_.fetch_add(1);
        state_.store((int)State::STAIR_ACTION);
        ROS_INFO("[FSM] RUN -> STAIR_ACTION (front legs prone/disabled; "
                 "rear pair moves together -> all legs stand); policy output preempted");
    }

    void finishFrontStairStepAction()
    {
        std::lock_guard<std::mutex> state_lk(state_mtx_);
        if ((State)state_.load() != State::STAIR_ACTION ||
            !stair_step_action_.frontComplete()) return;

        // 保留最后一个前腿目标，直到下一次策略推理提交，避免先跳回 default_angles。
        selectPolicy(stair_return_policy_, true, false);
        resetDynamicPd();
        stair_step_action_.cancel();
        stair_phase_ = -1;
        state_generation_.fetch_add(1);
        state_.store((int)State::RUN);
        ROS_INFO("[FSM] front stair stage complete -> RUN (%s); X can retry, Y is independent",
                 policyName(stair_return_policy_));
    }

    void finishRearStairStepAction()
    {
        std::lock_guard<std::mutex> state_lk(state_mtx_);
        if ((State)state_.load() != State::STAIR_ACTION ||
            !stair_step_action_.rearComplete()) return;

        // 保留最后一个恢复目标，直到下一次策略推理提交。
        selectPolicy(stair_return_policy_, true, false);
        resetDynamicPd();
        stair_step_action_.cancel();
        stair_phase_ = -1;
        state_generation_.fetch_add(1);
        state_.store((int)State::RUN);
        ROS_INFO("[FSM] rear stair stage complete -> RUN, resumed %s",
                 policyName(stair_return_policy_));
    }

    bool checkStairStepCommand(const char* stage)
    {
        double command[3];
        {
            std::lock_guard<std::mutex> cmd_lk(cmd_mtx_);
            std::memcpy(command, cmd_, sizeof(cmd_));
        }
        for (double value : command) {
            if (!std::isfinite(value)) {
                ROS_WARN("[Action] stair step %s rejected, velocity command is invalid", stage);
                return false;
            }
        }
        const double max_command = std::max({std::abs(command[0]),
                                             std::abs(command[1]),
                                             std::abs(command[2])});
        if (max_command > cfg_.stair_step.max_start_command) {
            ROS_WARN("[Action] stair step %s rejected, velocity command %.3f exceeds %.3f",
                     stage, max_command, cfg_.stair_step.max_start_command);
            return false;
        }
        return true;
    }

    bool checkStairStepPosture(const std::vector<double>& position,
                               const std::vector<double>& velocity,
                               const std::vector<double>& expected_position,
                               const char* stage) const
    {
        if (position.size() != (std::size_t)N_ ||
            velocity.size() != (std::size_t)N_ ||
            expected_position.size() != (std::size_t)N_) return false;
        double max_position_error = 0.0;
        double max_joint_velocity = 0.0;
        for (int i = 0; i < N_; ++i) {
            max_position_error = std::max(
                max_position_error, std::abs(position[i] - expected_position[i]));
            max_joint_velocity = std::max(max_joint_velocity, std::abs(velocity[i]));
        }
        if (max_position_error > cfg_.stair_step.max_start_pose_error ||
            max_joint_velocity > cfg_.stair_step.max_start_joint_velocity) {
            ROS_WARN_THROTTLE(0.5,
                              "[Action] stair step %s rejected, pose_error=%.3f velocity=%.3f",
                              stage, max_position_error, max_joint_velocity);
            return false;
        }
        return true;
    }

    // ===== 读取电机当前状态 (URDF 坐标系) =====
    // urdf_q  = m.q  * direction + motor_zero_angles
    // urdf_dq = m.dq * direction
    void readJointState()
    {
        std::lock_guard<std::mutex> lk(joint_mtx_);
        for (int i = 0; i < N_; ++i) {
            auto* st = robot_->Motors[i]->get_current_motor_state();
            const double mq = st ? st->position : 0.0;
            const double mv = st ? st->velocity : 0.0;
            q_[i]  = mq * cfg_.direction[i] + cfg_.motor_zero_angles[i];
            dq_[i] = mv * cfg_.direction[i];
        }
    }

    bool readFreshJointStateForAction(std::vector<double>& position,
                                      std::vector<double>& velocity)
    {
        const ros::Time now = ros::Time::now();
        position.resize(N_);
        velocity.resize(N_);

        std::lock_guard<std::mutex> joint_lk(joint_mtx_);
        for (int i = 0; i < N_; ++i) {
            auto* feedback = robot_->Motors[i]->get_current_motor_state();
            if (feedback == nullptr ||
                !std::isfinite(feedback->position) ||
                !std::isfinite(feedback->velocity) ||
                !std::isfinite(feedback->torque)) {
                ROS_WARN("[Action] jump rejected, motor %d feedback is invalid", i);
                position.clear();
                velocity.clear();
                return false;
            }

            const double age = now.toSec() - feedback->time;
            if (feedback->time <= 0.0 || age < -0.05 ||
                age > cfg_.motor_protection.timeout_sec) {
                ROS_WARN("[Action] jump rejected, motor %d feedback age=%.3fs", i, age);
                position.clear();
                velocity.clear();
                return false;
            }

            const double urdf_position =
                feedback->position * cfg_.direction[i] + cfg_.motor_zero_angles[i];
            const double urdf_velocity = feedback->velocity * cfg_.direction[i];
            if (!std::isfinite(urdf_position) || !std::isfinite(urdf_velocity) ||
                urdf_position < cfg_.joint_lower[i] || urdf_position > cfg_.joint_upper[i]) {
                ROS_WARN("[Action] jump rejected, motor %d state outside joint limits", i);
                position.clear();
                velocity.clear();
                return false;
            }
            position[i] = urdf_position;
            velocity[i] = urdf_velocity;
        }

        q_ = position;
        dq_ = velocity;
        return true;
    }

    bool checkJumpPosture(const std::vector<double>& position,
                          const std::vector<double>& velocity,
                          const char* stage) const
    {
        double max_position_error = 0.0;
        double max_joint_velocity = 0.0;
        for (int i = 0; i < N_; ++i) {
            max_position_error = std::max(
                max_position_error, std::abs(position[i] - cfg_.default_angles[i]));
            max_joint_velocity = std::max(max_joint_velocity, std::abs(velocity[i]));
        }
        if (max_position_error > cfg_.jump.max_start_pose_error ||
            max_joint_velocity > cfg_.jump.max_start_joint_velocity) {
            ROS_WARN_THROTTLE(0.5,
                              "[Action] jump %s rejected, pose_error=%.3f velocity=%.3f",
                              stage, max_position_error, max_joint_velocity);
            return false;
        }
        return true;
    }

    bool checkJumpImuSafety(const char* stage, bool* feedback_valid = nullptr)
    {
        if (feedback_valid != nullptr) *feedback_valid = false;
        double angular_velocity[3], gravity[3];
        ros::Time updated_at;
        {
            std::lock_guard<std::mutex> imu_lk(imu_mtx_);
            std::memcpy(angular_velocity, ang_vel_, sizeof(ang_vel_));
            std::memcpy(gravity, gravity_, sizeof(gravity_));
            updated_at = imu_updated_at_;
        }

        const double imu_age = (ros::Time::now() - updated_at).toSec();
        if (updated_at.isZero() || imu_age < -0.05 || imu_age > cfg_.jump.max_imu_age) {
            ROS_WARN_THROTTLE(0.5,
                              "[Action] jump %s rejected, IMU age=%.3fs", stage, imu_age);
            return false;
        }

        double gravity_norm_sq = 0.0;
        double max_angular_velocity = 0.0;
        for (int i = 0; i < 3; ++i) {
            if (!std::isfinite(angular_velocity[i]) || !std::isfinite(gravity[i])) {
                ROS_WARN_THROTTLE(0.5,
                                  "[Action] jump %s rejected, IMU data is invalid", stage);
                return false;
            }
            gravity_norm_sq += gravity[i] * gravity[i];
            max_angular_velocity = std::max(max_angular_velocity, std::abs(angular_velocity[i]));
        }
        const double gravity_norm = std::sqrt(gravity_norm_sq);
        if (gravity_norm < 0.8 || gravity_norm > 1.2) {
            ROS_WARN_THROTTLE(0.5,
                              "[Action] jump %s rejected, gravity norm=%.3f",
                              stage, gravity_norm);
            return false;
        }
        if (feedback_valid != nullptr) *feedback_valid = true;

        const double upright_cos = std::clamp(-gravity[2] / gravity_norm, -1.0, 1.0);
        const double tilt = std::acos(upright_cos);
        if (tilt > cfg_.jump.max_start_tilt ||
            max_angular_velocity > cfg_.jump.max_start_angular_velocity) {
            ROS_WARN_THROTTLE(0.5,
                              "[Action] jump %s rejected, tilt=%.3f angular_velocity=%.3f",
                              stage, tilt, max_angular_velocity);
            return false;
        }
        return true;
    }

    bool checkStairStepImuSafety(const char* stage)
    {
        double angular_velocity[3], gravity[3];
        ros::Time updated_at;
        {
            std::lock_guard<std::mutex> imu_lk(imu_mtx_);
            std::memcpy(angular_velocity, ang_vel_, sizeof(ang_vel_));
            std::memcpy(gravity, gravity_, sizeof(gravity_));
            updated_at = imu_updated_at_;
        }

        const double imu_age = (ros::Time::now() - updated_at).toSec();
        if (updated_at.isZero() || imu_age < -0.05 ||
            imu_age > cfg_.stair_step.max_imu_age) {
            ROS_WARN_THROTTLE(0.5,
                              "[Action] stair step %s rejected, IMU age=%.3fs",
                              stage, imu_age);
            return false;
        }

        double gravity_norm_sq = 0.0;
        double max_angular_velocity = 0.0;
        for (int i = 0; i < 3; ++i) {
            if (!std::isfinite(angular_velocity[i]) || !std::isfinite(gravity[i])) {
                ROS_WARN_THROTTLE(0.5,
                                  "[Action] stair step %s rejected, IMU data is invalid",
                                  stage);
                return false;
            }
            gravity_norm_sq += gravity[i] * gravity[i];
            max_angular_velocity = std::max(max_angular_velocity,
                                            std::abs(angular_velocity[i]));
        }
        const double gravity_norm = std::sqrt(gravity_norm_sq);
        if (gravity_norm < 0.8 || gravity_norm > 1.2) {
            ROS_WARN_THROTTLE(0.5,
                              "[Action] stair step %s rejected, gravity norm=%.3f",
                              stage, gravity_norm);
            return false;
        }

        // 上楼时纵向俯仰是正常状态，侧向横滚仍需严格限制。
        const double pitch = std::abs(std::atan2(
            gravity[0], std::hypot(gravity[1], gravity[2])));
        const double roll = std::abs(std::atan2(-gravity[1], -gravity[2]));
        if (pitch > cfg_.stair_step.max_start_pitch ||
            roll > cfg_.stair_step.max_start_roll ||
            max_angular_velocity > cfg_.stair_step.max_start_angular_velocity) {
            ROS_WARN_THROTTLE(
                0.5,
                "[Action] stair step %s rejected, pitch=%.3f roll=%.3f "
                "angular_velocity=%.3f",
                stage, pitch, roll, max_angular_velocity);
            return false;
        }
        return true;
    }

    // 平滑 SmoothStep 插值 t in [0,1]
    static double smoothStep(double t)
    {
        t = std::clamp(t, 0.0, 1.0);
        return t * t * (3.0 - 2.0 * t);
    }

    // ===== PD 循环 1000Hz =====
    void pdLoop()
    {
        ros::Rate rate(cfg_.pd_hz);
        while (ros::ok() && running_.load()) {
            State state_snapshot;
            unsigned int state_generation;
            bool finish_jump_after_send = false;
            bool finish_front_stair_after_send = false;
            bool finish_rear_stair_after_send = false;
            {
                std::lock_guard<std::mutex> state_lk(state_mtx_);
                state_snapshot = (State)state_.load();
                state_generation = state_generation_.load();
                readJointState();

                switch (state_snapshot) {
                    case State::IDLE: {
                        // 0 电流: 用 0 增益位控 (kp=0, kd=0)
                        for (int i = 0; i < N_; ++i) {
                            robot_->Motors[i]->pos_vel_kp_kd(0.0f, 0.0f, 0.0f, 0.0f);
                        }
                        break;
                    }
                    case State::STAND: {
                        interpAndCommand(/*to=*/cfg_.default_angles, cfg_.stand_duration);
                        break;
                    }
                    case State::SIT: {
                        interpAndCommand(/*to=*/cfg_.sit_angles, cfg_.sit_duration);
                        break;
                    }
                    case State::RUN: {
                        // RL 线程已经写好 target_q_ (URDF 坐标系)
                        std::vector<double> tgt(N_);
                        {
                            std::lock_guard<std::mutex> lk(target_mtx_);
                            tgt = target_q_;
                        }
                        if (cfg_.dynamic_pd.enabled) {
                            updateDynamicPdGains(tgt);
                            sendUrdfTargetsWithGains(tgt, dynamic_kp_, dynamic_kd_);
                        } else {
                            sendUrdfTargets(tgt);
                        }
                        break;
                    }
                    case State::ACTION: {
                        const auto sample = jump_action_.sample(ros::Time::now().toSec());
                        std::vector<double> target = cfg_.default_angles;
                        double kp_scale = 1.0;
                        double kd_scale = 1.0;

                        if (sample.status == actions::SequenceStatus::IDLE) {
                            if (!jump_settling_) {
                                ROS_ERROR_THROTTLE(
                                    1.0,
                                    "[Action] jump sequence became idle while ACTION is active");
                            }
                            finish_jump_after_send = true;
                        } else {
                            target = sample.target;
                            kp_scale = sample.kp_scale;
                            kd_scale = sample.kd_scale;
                            if ((int)sample.phase != jump_phase_) {
                                jump_phase_ = (int)sample.phase;
                                ROS_INFO("[Action] quadruped_jump phase=%s",
                                         sample.phase_name.c_str());
                            }
                            finish_jump_after_send =
                                sample.status == actions::SequenceStatus::FINISHED;
                        }

                        std::vector<double> action_kp = cfg_.stand_kp;
                        std::vector<double> action_kd = cfg_.stand_kd;
                        for (int i = 0; i < N_; ++i) {
                            action_kp[i] = std::min(action_kp[i] * kp_scale, cfg_.jump.max_kp);
                            action_kd[i] = std::min(action_kd[i] * kd_scale, cfg_.jump.max_kd);
                        }
                        {
                            std::lock_guard<std::mutex> target_lk(target_mtx_);
                            target_q_ = target;
                        }
                        sendUrdfTargetsWithGains(target, action_kp, action_kd);
                        break;
                    }
                    case State::STAIR_ACTION: {
                        const auto sample = stair_step_action_.sample(ros::Time::now().toSec());
                        std::vector<double> target = cfg_.default_angles;

                        if (sample.status == actions::SequenceStatus::IDLE) {
                            ROS_ERROR_THROTTLE(
                                1.0,
                                "[Action] stair sequence became idle while STAIR_ACTION is active");
                        } else {
                            target = sample.target;
                            if ((int)sample.phase != stair_phase_) {
                                stair_phase_ = (int)sample.phase;
                                ROS_INFO("[Action] stair_step phase=%s", sample.phase_name.c_str());
                            }
                            finish_front_stair_after_send =
                                sample.stage == actions::StairStepStage::FRONT_COMPLETE;
                            finish_rear_stair_after_send =
                                sample.stage == actions::StairStepStage::REAR_COMPLETE;
                        }

                        std::vector<double> action_kp = cfg_.stand_kp;
                        std::vector<double> action_kd = cfg_.stand_kd;
                        for (int i = 0; i < N_; ++i) {
                            const double kp_scale = sample.kp_scale.size() == (std::size_t)N_
                                ? sample.kp_scale[i] : 1.0;
                            const double kd_scale = sample.kd_scale.size() == (std::size_t)N_
                                ? sample.kd_scale[i] : 1.0;
                            action_kp[i] = std::min(action_kp[i] * kp_scale,
                                                    cfg_.stair_step.max_kp);
                            action_kd[i] = std::min(action_kd[i] * kd_scale,
                                                    cfg_.stair_step.max_kd);
                        }
                        {
                            std::lock_guard<std::mutex> target_lk(target_mtx_);
                            target_q_ = target;
                        }
                        sendUrdfTargetsWithGains(target, action_kp, action_kd);
                        break;
                    }
                }
            }

            // 串口发送可能阻塞，不能持有 FSM 锁。状态已变化时丢弃刚准备的旧命令。
            if (state_generation != state_generation_.load()) continue;
            robot_->motor_send_2();
            if (finish_jump_after_send) finishJumpAction();
            if (finish_front_stair_after_send) finishFrontStairStepAction();
            if (finish_rear_stair_after_send) finishRearStairStepAction();
            rate.sleep();
        }
    }

    // 依据 traj_t0_ 在 [0,duration] 区间从 *_start_q_ 到 to 平滑插值
    void interpAndCommand(const std::vector<double>& to, double duration)
    {
        const State s = (State)state_.load();
        const double now = (ros::Time::now() - traj_t0_).toSec();
        const double t = std::clamp(now / std::max(duration, 1e-3), 0.0, 1.0);
        const double a = smoothStep(t);
        std::vector<double> tgt(N_);
        std::vector<double>* start_q = nullptr;
        {
            std::lock_guard<std::mutex> lk(traj_mtx_);
            start_q = (s == State::STAND) ? &stand_start_q_ : &sit_start_q_;
            for (int i = 0; i < N_; ++i) {
                tgt[i] = (*start_q)[i] * (1.0 - a) + to[i] * a;
            }
        }
        if (s == State::STAND) {
            sendUrdfTargetsWithGains(tgt, cfg_.stand_kp, cfg_.stand_kd);
        } else {
            sendUrdfTargetsWithGains(tgt, cfg_.sit_kp, cfg_.sit_kd);
        }
    }

    double dynamicPdAlpha() const
    {
        const double dt = 1.0 / std::max(cfg_.pd_hz, 1e-6);
        double alpha = cfg_.dynamic_pd.filter_alpha;
        if (cfg_.dynamic_pd.filter_time_constant_s > 0.0) {
            alpha = 1.0 - std::exp(-dt / cfg_.dynamic_pd.filter_time_constant_s);
        }
        return std::clamp(alpha, 0.0, 1.0);
    }

    double scaledPolicyAction(int i, float action_value) const
    {
        double scaled = static_cast<double>(action_value) * cfg_.action_scale;
        if (i % 3 == 0) scaled *= cfg_.dynamic_pd.hip_reduction;
        return scaled;
    }

    void resetDynamicPd()
    {
        std::fill(dynamic_kp_scale_.begin(), dynamic_kp_scale_.end(), 1.0);
        std::fill(dynamic_kd_scale_.begin(), dynamic_kd_scale_.end(), 1.0);
        dynamic_kp_ = cfg_.kp;
        dynamic_kd_ = cfg_.kd;
    }

    void updateDynamicPdGains(const std::vector<double>& urdf_target)
    {
        if ((int)dynamic_kp_scale_.size() != N_ || (int)dynamic_kd_scale_.size() != N_) {
            dynamic_kp_scale_.assign(N_, 1.0);
            dynamic_kd_scale_.assign(N_, 1.0);
        }
        dynamic_kp_.resize(N_);
        dynamic_kd_.resize(N_);

        std::vector<float> current_action;
        std::vector<float> previous_action;
        {
            std::lock_guard<std::mutex> lk(rl_mtx_);
            current_action = last_action_;
            previous_action = previous_action_;
        }
        if ((int)current_action.size() != N_ || (int)previous_action.size() != N_) {
            current_action.assign(N_, 0.0f);
            previous_action.assign(N_, 0.0f);
        }

        constexpr double eps = 1e-6;
        const auto& p = cfg_.dynamic_pd;
        const double action_scale_ref = std::max(std::abs(cfg_.action_scale), eps);
        const double velocity_scale_ref = std::max(std::abs(p.max_velocity), eps);
        const double pos_denom = std::max(std::abs(action_scale_ref * p.position_error_ref_scale), eps);
        const double vel_denom = std::max(std::abs(velocity_scale_ref * p.velocity_ref_scale), eps);
        const double action_delta_denom = std::max(std::abs(action_scale_ref * p.action_delta_ref_scale), eps);
        const double kp_min = std::min(p.kp_scale_min, p.kp_scale_max);
        const double kp_max = std::max(p.kp_scale_min, p.kp_scale_max);
        const double kd_min = std::min(p.kd_scale_min, p.kd_scale_max);
        const double kd_max = std::max(p.kd_scale_min, p.kd_scale_max);
        const double alpha = dynamicPdAlpha();

        for (int i = 0; i < N_; ++i) {
            const double pos_error_ratio = std::abs(urdf_target[i] - q_[i]) / pos_denom;
            const double velocity_ratio = std::abs(dq_[i]) / vel_denom;
            const double action_delta_ratio =
                std::abs(scaledPolicyAction(i, current_action[i]) -
                         scaledPolicyAction(i, previous_action[i])) / action_delta_denom;

            double kp_scale = 1.0
                + p.kp_error_gain * pos_error_ratio
                - p.kp_velocity_gain * velocity_ratio
                - p.kp_action_delta_gain * action_delta_ratio;
            double kd_scale = 1.0
                + p.kd_error_gain * pos_error_ratio
                + p.kd_velocity_gain * velocity_ratio
                + p.kd_action_delta_gain * action_delta_ratio;

            kp_scale = std::clamp(kp_scale, kp_min, kp_max);
            kd_scale = std::clamp(kd_scale, kd_min, kd_max);

            dynamic_kp_scale_[i] = (1.0 - alpha) * dynamic_kp_scale_[i] + alpha * kp_scale;
            dynamic_kd_scale_[i] = (1.0 - alpha) * dynamic_kd_scale_[i] + alpha * kd_scale;
            dynamic_kp_[i] = cfg_.kp[i] * dynamic_kp_scale_[i];
            dynamic_kd_[i] = cfg_.kd[i] * dynamic_kd_scale_[i];
        }
    }

    // 发送 URDF 坐标系下的目标到电机
    void sendUrdfTargets(const std::vector<double>& urdf_target)
    {
        sendUrdfTargetsWithGains(urdf_target, cfg_.kp, cfg_.kd);
    }

    void sendUrdfTargetsWithGains(
        const std::vector<double>& urdf_target,
        const std::vector<double>& kp,
        const std::vector<double>& kd)
    {
        // 先在 URDF 系做 clip
        for (int i = 0; i < N_; ++i) {
            double t = std::clamp(urdf_target[i], cfg_.joint_lower[i], cfg_.joint_upper[i]);
            const double m_target = (t - cfg_.motor_zero_angles[i]) * cfg_.direction[i];
            const double dq_motor = dq_[i] * cfg_.direction[i];
            double tau_ff = -cfg_.joint_damping[i] * dq_motor;
            constexpr double friction_deadband = 0.1;
            // 动作组可用 kp=kd=0 请求关节失能；此时也关闭被动项补偿，
            // 最终发送零位置刚度、零速度刚度和零前馈力矩。
            if (kp[i] <= 0.0 && kd[i] <= 0.0) {
                tau_ff = 0.0;
            } else if (std::abs(dq_motor) > friction_deadband) {
                tau_ff -= cfg_.joint_frictionloss[i] * std::copysign(1.0, dq_motor);
            }
            robot_->Motors[i]->pos_vel_tqe_kp_kd(
                (float)m_target, 0.0f, (float)tau_ff, (float)kp[i], (float)kd[i]);
        }
    }

    // ===== RL 循环 50Hz =====
    void rlLoop()
    {
        ros::Rate rate(cfg_.rl_hz);
        std::vector<float> current_obs(cfg_.num_one_step_obs, 0.0f);
        std::vector<float> action(cfg_.num_actions, 0.0f);
        while (ros::ok() && running_.load()) {
            if ((State)state_.load() != State::RUN) {
                rate.sleep();
                continue;
            }

            // === 构造单步观测 (与 deploy_galileo_keyboard.py current_obs 一致) ===
            // [cmd*scale (3), ang_vel*scale (3), gravity (3),
            //  qj=(q-default)*scale (12), dqj=dq*scale (12), last_action (12)]
            double cmd_local[3], avel[3], grav[3];
            { std::lock_guard<std::mutex> lk(cmd_mtx_); std::memcpy(cmd_local, cmd_, sizeof(cmd_)); }
            { std::lock_guard<std::mutex> lk(imu_mtx_);
              std::memcpy(avel, ang_vel_, sizeof(ang_vel_));
              std::memcpy(grav, gravity_, sizeof(gravity_));
            }
            std::vector<double> q_local, dq_local;
            { std::lock_guard<std::mutex> lk(joint_mtx_); q_local = q_; dq_local = dq_; }

            current_obs[0] = (float)(cmd_local[0] * cfg_.cmd_scale[0]);
            current_obs[1] = (float)(cmd_local[1] * cfg_.cmd_scale[1]);
            current_obs[2] = (float)(cmd_local[2] * cfg_.cmd_scale[2]);
            current_obs[3] = (float)(avel[0] * cfg_.ang_vel_scale);
            current_obs[4] = (float)(avel[1] * cfg_.ang_vel_scale);
            current_obs[5] = (float)(avel[2] * cfg_.ang_vel_scale);
            current_obs[6] = (float)grav[0];
            current_obs[7] = (float)grav[1];
            current_obs[8] = (float)grav[2];
            for (int i = 0; i < N_; ++i) {
                current_obs[9 + i]                 = (float)((q_local[i] - cfg_.default_angles[i]) * cfg_.dof_pos_scale);
                current_obs[9 + N_ + i]            = (float)(dq_local[i] * cfg_.dof_vel_scale);
            }
            // === frame_stack: 把 current_obs 塞到 obs 头部, 旧的整体后移 ===
            Policy policy;
            unsigned int policy_generation;
            std::vector<float> obs_copy;
            {
                std::lock_guard<std::mutex> lk(rl_mtx_);
                policy = (Policy)active_policy_.load();
                policy_generation = policy_generation_.load();
                for (int i = 0; i < N_; ++i) {
                    current_obs[9 + 2 * N_ + i] = last_action_[i];
                }
                for (auto& v : current_obs) {
                    v = std::clamp(v, (float)-cfg_.clip_obs, (float)cfg_.clip_obs);
                }
                const int S = cfg_.num_one_step_obs;
                // shift: obs[S:] = obs[:-S]; obs[:S] = current_obs
                std::memmove(obs_.data() + S, obs_.data(),
                             (cfg_.num_obs - S) * sizeof(float));
                std::memcpy(obs_.data(), current_obs.data(), S * sizeof(float));
                obs_copy = obs_;
            }

            // === 推理 ===
            RKNNRunner& runner = policy == Policy::POLICY1 ? rknn_policy1_ : rknn_policy2_;
            if (!runner.run(obs_copy.data(), action.data())) continue;

            // clip action + 计算 target_q (URDF)
            std::vector<double> new_target(N_);
            for (int i = 0; i < N_; ++i) {
                action[i] = std::clamp(action[i], (float)-cfg_.clip_action, (float)cfg_.clip_action);
                new_target[i] = action[i] * cfg_.action_scale + cfg_.default_angles[i];
            }
            {
                std::lock_guard<std::mutex> rl_lk(rl_mtx_);
                if (policy_generation != policy_generation_.load() ||
                    (State)state_.load() != State::RUN) {
                    continue;
                }
                std::lock_guard<std::mutex> target_lk(target_mtx_);
                previous_action_ = last_action_;
                std::memcpy(last_action_.data(), action.data(), N_ * sizeof(float));
                target_q_ = new_target;
            }

            rate.sleep();
        }
    }

    void motorMonitorLoop()
    {
        ros::Rate rate(10.0);
        while (ros::ok() && running_.load()) {
            const bool healthy = checkMotorHealth();

            if (!healthy && motor_comm_healthy_.load()) {
                motor_comm_healthy_.store(false);
                ROS_ERROR("[MotorMonitor] Motor feedback lost or abnormal. Switching to SIT for protection.");

                transitionTo(State::SIT, true);
            } else if (healthy && !motor_comm_healthy_.load()) {
                motor_comm_healthy_.store(true);
                ROS_INFO("[MotorMonitor] Motor feedback recovered.");
            }

            rate.sleep();
        }
    }

    bool checkMotorHealth()
    {
        const ros::Time now = ros::Time::now();
        if ((now - protection_started_at_).toSec() < cfg_.motor_protection.startup_grace_sec) {
            return true;
        }

        for (int i = 0; i < N_; ++i) {
            auto* state = robot_->Motors[i]->get_current_motor_state();
            if (state == nullptr) {
                ROS_WARN_THROTTLE(1.0, "[MotorMonitor] Motor %d state is null", i);
                return false;
            }
            if (!std::isfinite(state->position) ||
                !std::isfinite(state->velocity) ||
                !std::isfinite(state->torque)) {
                ROS_WARN_THROTTLE(1.0, "[MotorMonitor] Motor %d state has non-finite value", i);
                return false;
            }

            const double age = now.toSec() - state->time;
            if (state->time <= 0.0 || age > cfg_.motor_protection.timeout_sec) {
                ROS_WARN_THROTTLE(1.0, "[MotorMonitor] Motor %d timeout %.3fs last=%.3f",
                                  i, age, state->time);
                return false;
            }

            if (std::abs(state->position) > cfg_.motor_protection.position_threshold ||
                state->position < -900.0) {
                ROS_WARN_THROTTLE(1.0, "[MotorMonitor] Motor %d position anomaly %.3f",
                                  i, state->position);
                return false;
            }

            if (std::abs(state->velocity) > cfg_.motor_protection.velocity_threshold) {
                ROS_WARN_THROTTLE(1.0, "[MotorMonitor] Motor %d velocity anomaly %.3f",
                                  i, state->velocity);
                return false;
            }
        }

        return true;
    }

    // ===== 日志循环 (10Hz 发布关节状态) =====
    void logLoop()
    {
        ros::Rate rate(10.0);
        while (ros::ok() && running_.load()) {
            sensor_msgs::JointState st, tg;
            st.header.stamp = ros::Time::now();
            tg.header.stamp = st.header.stamp;
            std::vector<double> q_local, dq_local, t_local;
            { std::lock_guard<std::mutex> lk(joint_mtx_);  q_local = q_; dq_local = dq_; }
            { std::lock_guard<std::mutex> lk(target_mtx_); t_local = target_q_; }
            st.name.reserve(N_); st.position.reserve(N_); st.velocity.reserve(N_);
            tg.position.reserve(N_);
            for (int i = 0; i < N_; ++i) {
                st.name.push_back("j" + std::to_string(i));
                st.position.push_back(q_local[i]);
                st.velocity.push_back(dq_local[i]);
                tg.position.push_back(t_local[i]);
            }
            pub_state_.publish(st);
            pub_target_.publish(tg);
            rate.sleep();
        }
    }

private:
    ros::NodeHandle nh_, nhp_;
    Cfg cfg_;
    int N_{12};
    std::shared_ptr<livelybot_serial::robot> robot_;
    RKNNRunner rknn_policy1_;
    RKNNRunner rknn_policy2_;
    actions::QuadrupedJump jump_action_;
    actions::QuadrupedStairStep stair_step_action_;

    std::atomic<int>  state_{(int)State::IDLE};
    std::atomic<unsigned int> state_generation_{0};
    std::atomic<int>  active_policy_{(int)Policy::POLICY1};
    std::atomic<unsigned int> policy_generation_{0};
    std::atomic<bool> running_{false};
    std::mutex state_mtx_;
    bool lb_latch_{false};
    bool a_latch_{false};
    bool x_latch_{false};
    bool y_latch_{false};
    bool b_latch_{false};
    int jump_phase_{-1};
    bool jump_settling_{false};
    Policy jump_return_policy_{Policy::POLICY1};
    ros::Time jump_settle_started_at_;
    ros::Time jump_last_finish_check_;
    std::atomic<bool> motor_comm_healthy_{true};
    ros::Time protection_started_at_;
    int stair_phase_{-1};
    Policy stair_return_policy_{Policy::POLICY1};

    // 共享数据
    std::mutex imu_mtx_;
    double ang_vel_[3]{0,0,0}, gravity_[3]{0,0,-1};
    ros::Time imu_updated_at_;
    std::mutex cmd_mtx_;
    double cmd_[3]{0,0,0};
    std::mutex joint_mtx_;
    std::vector<double> q_, dq_;
    std::mutex target_mtx_;
    std::vector<double> target_q_;
    std::mutex rl_mtx_;
    std::vector<float> obs_;
    std::vector<float> last_action_;
    std::vector<float> previous_action_;
    std::vector<double> dynamic_kp_scale_, dynamic_kd_scale_;
    std::vector<double> dynamic_kp_, dynamic_kd_;
    std::mutex traj_mtx_;
    std::vector<double> stand_start_q_, sit_start_q_;
    ros::Time traj_t0_;

    ros::Subscriber sub_imu_, sub_joy_, sub_cmd_;
    ros::Publisher  pub_state_, pub_target_;
    std::thread     pd_thread_, rl_thread_, log_thread_, motor_monitor_thread_;
};

}  // namespace qd

int main(int argc, char** argv)
{
    ros::init(argc, argv, "quadruped_deploy_node");
    ros::NodeHandle nh;
    ros::NodeHandle nhp("~");

    qd::DeployNode node(nh, nhp);
    if (!node.init()) {
        ROS_ERROR("init failed");
        return 1;
    }
    node.start();

    ros::AsyncSpinner spinner(2);
    spinner.start();
    ros::waitForShutdown();

    node.stop();
    return 0;
}

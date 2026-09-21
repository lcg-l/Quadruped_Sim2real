// DreamWaQ ri_4438 hardware deployment node.
//
// Policy input contract:
//   one observation = 45 values
//   history         = 5 oldest-to-newest observations = 225 values
//   action output   = 12 values
//
// The 45 values must stay in the same order as
// legged_gym/envs/base/legged_robot.py:
//   [base_ang_vel, projected_gravity, command, dof_pos, dof_vel, action]
//
// The RKNN file is the fused DreamWaQ graph produced by
// tools/model_convert/convert_model.sh. It owns CENet velocity/latent
// estimation and the actor; this node only builds and shifts the history.

#include <ros/ros.h>
#include <sensor_msgs/Imu.h>
#include <sensor_msgs/JointState.h>
#include <geometry_msgs/Twist.h>
#include <sim2real_msg/Joy.h>

#include <livelybot_serial/hardware/robot.h>
#include <rknn_api.h>

#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstring>
#include <fstream>
#include <memory>
#include <mutex>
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
};

const char* stateName(State state)
{
    switch (state) {
        case State::IDLE:  return "IDLE";
        case State::STAND: return "STAND";
        case State::RUN:   return "RUN";
        case State::SIT:   return "SIT";
    }
    return "UNKNOWN";
}

struct Cfg
{
    int num_actions{12};
    int num_one_step_obs{45};
    int frame_stack{5};
    int num_obs{45};

    std::vector<std::string> joint_names;
    std::vector<int> direction;
    std::vector<double> default_angles;
    std::vector<double> motor_zero_angles;
    std::vector<double> sit_angles;
    std::vector<double> stand_sit_kp;
    std::vector<double> stand_sit_kd;
    std::vector<double> policy_kp;
    std::vector<double> policy_kd;
    std::vector<double> joint_damping;
    std::vector<double> joint_frictionloss;
    std::vector<double> joint_lower;
    std::vector<double> joint_upper;

    double lin_vel_scale{2.0};
    double ang_vel_scale{0.25};
    double dof_pos_scale{1.0};
    double dof_vel_scale{0.05};
    double action_scale{0.15381525329142837};
    std::vector<double> cmd_scale;

    double clip_obs{100.0};
    double clip_action{100.0};
    double pd_hz{1000.0};
    double rl_hz{50.0};

    double cmd_vx_max{1.0};
    double cmd_vy_max{1.0};
    double cmd_wz_max{2.5};

    double stand_duration{3.0};
    double sit_duration{3.0};
    // When enabled, STAND/SIT Kd is applied to filtered measured velocity as
    // software torque feed-forward instead of the motor's raw-velocity D loop.
    bool stand_sit_kd_filter_enabled{true};
    double stand_sit_kd_filter_tau{0.02};

    // Kept in the deployment snapshot so the hardware profile documents the
    // same actuator envelope as the DreamWaQ training config.
    bool tn_curve_enabled{true};
    double curve_param_a{-0.128416};
    double curve_param_b{-0.699618};
    double curve_param_c{19.833274};
    double max_torque{10.0};
    double max_velocity{20.0};
    double saturation_effort{10.0};

    std::string policy_path_full;

    int policy_input_dim() const
    {
        return num_one_step_obs * frame_stack;
    }

    bool loadFromRos(ros::NodeHandle& nh)
    {
        bool ok = true;
        ok &= nh.getParam("num_actions", num_actions);
        ok &= nh.getParam("num_one_step_obs", num_one_step_obs);
        ok &= nh.getParam("frame_stack", frame_stack);
        ok &= nh.getParam("num_obs", num_obs);

        ok &= nh.getParam("joint_names", joint_names);
        ok &= nh.getParam("direction", direction);
        ok &= nh.getParam("default_angles", default_angles);
        ok &= nh.getParam("motor_zero_angles", motor_zero_angles);
        ok &= nh.getParam("sit_angles", sit_angles);
        const bool has_split_pd =
            nh.hasParam("stand_sit_kp") ||
            nh.hasParam("stand_sit_kd") ||
            nh.hasParam("policy_kp") ||
            nh.hasParam("policy_kd");
        if (has_split_pd) {
            ok &= nh.getParam("stand_sit_kp", stand_sit_kp);
            ok &= nh.getParam("stand_sit_kd", stand_sit_kd);
            ok &= nh.getParam("policy_kp", policy_kp);
            ok &= nh.getParam("policy_kd", policy_kd);
        } else {
            // Compatibility with older deployment files that only expose one
            // PD group. New profiles should always use the split parameters.
            std::vector<double> legacy_kp;
            std::vector<double> legacy_kd;
            ok &= nh.getParam("kp", legacy_kp);
            ok &= nh.getParam("kd", legacy_kd);
            stand_sit_kp = legacy_kp;
            stand_sit_kd = legacy_kd;
            policy_kp = legacy_kp;
            policy_kd = legacy_kd;
            ROS_WARN(
                "[Cfg] using legacy kp/kd for both STAND/SIT and RUN; "
                "define split PD parameters"
            );
        }
        // Optional feed-forward terms. Keep zero defaults when the
        // deployment profile leaves the MuJoCo passive terms commented out.
        joint_damping.assign(num_actions, 0.0);
        joint_frictionloss.assign(num_actions, 0.0);
        if (
            nh.hasParam("joint_damping") &&
            !nh.getParam("joint_damping", joint_damping)
        ) {
            ROS_ERROR("[Cfg] invalid optional joint_damping parameter");
            return false;
        }
        if (
            nh.hasParam("joint_frictionloss") &&
            !nh.getParam("joint_frictionloss", joint_frictionloss)
        ) {
            ROS_ERROR("[Cfg] invalid optional joint_frictionloss parameter");
            return false;
        }
        ok &= nh.getParam("joint_lower", joint_lower);
        ok &= nh.getParam("joint_upper", joint_upper);
        ok &= nh.getParam("cmd_scale", cmd_scale);
        ok &= nh.getParam("policy_path_full", policy_path_full);

        nh.param("lin_vel_scale", lin_vel_scale, lin_vel_scale);
        nh.param("ang_vel_scale", ang_vel_scale, ang_vel_scale);
        nh.param("dof_pos_scale", dof_pos_scale, dof_pos_scale);
        nh.param("dof_vel_scale", dof_vel_scale, dof_vel_scale);
        nh.param("action_scale", action_scale, action_scale);
        nh.param("clip_obs", clip_obs, clip_obs);
        nh.param("clip_action", clip_action, clip_action);
        nh.param("pd_hz", pd_hz, pd_hz);
        nh.param("rl_hz", rl_hz, rl_hz);
        nh.param("cmd_vx_max", cmd_vx_max, cmd_vx_max);
        nh.param("cmd_vy_max", cmd_vy_max, cmd_vy_max);
        nh.param("cmd_wz_max", cmd_wz_max, cmd_wz_max);
        nh.param("stand_duration", stand_duration, stand_duration);
        nh.param("sit_duration", sit_duration, sit_duration);
        nh.param(
            "stand_sit_kd_filter_enabled",
            stand_sit_kd_filter_enabled,
            stand_sit_kd_filter_enabled
        );
        nh.param(
            "stand_sit_kd_filter_tau",
            stand_sit_kd_filter_tau,
            stand_sit_kd_filter_tau
        );
        nh.param("tn_curve_enabled", tn_curve_enabled, tn_curve_enabled);
        nh.param("curve_param_a", curve_param_a, curve_param_a);
        nh.param("curve_param_b", curve_param_b, curve_param_b);
        nh.param("curve_param_c", curve_param_c, curve_param_c);
        nh.param("max_torque", max_torque, max_torque);
        nh.param("max_velocity", max_velocity, max_velocity);
        nh.param("saturation_effort", saturation_effort, saturation_effort);

        if (!ok) {
            ROS_ERROR("[Cfg] missing required DreamWaQ deployment parameter");
            return false;
        }

        const auto valid_joint_vector = [this](const std::vector<double>& values) {
            return static_cast<int>(values.size()) == num_actions;
        };
        if (
            num_actions != 12 ||
            num_one_step_obs != 45 ||
            frame_stack != 5 ||
            num_obs != 45 ||
            static_cast<int>(joint_names.size()) != num_actions ||
            static_cast<int>(direction.size()) != num_actions ||
            !valid_joint_vector(default_angles) ||
            !valid_joint_vector(motor_zero_angles) ||
            !valid_joint_vector(sit_angles) ||
            !valid_joint_vector(stand_sit_kp) ||
            !valid_joint_vector(stand_sit_kd) ||
            !valid_joint_vector(policy_kp) ||
            !valid_joint_vector(policy_kd) ||
            !valid_joint_vector(joint_damping) ||
            !valid_joint_vector(joint_frictionloss) ||
            !valid_joint_vector(joint_lower) ||
            !valid_joint_vector(joint_upper) ||
            static_cast<int>(cmd_scale.size()) != 3 ||
            policy_input_dim() != 225
        ) {
            ROS_ERROR(
                "[Cfg] this node only supports DreamWaQ ri_4438 "
                "(actions=12, obs=45, history=5, input=225)"
            );
            return false;
        }
        if (pd_hz <= 0.0 || rl_hz <= 0.0 || clip_obs <= 0.0 || clip_action <= 0.0) {
            ROS_ERROR("[Cfg] control frequencies and clip limits must be positive");
            return false;
        }
        if (!std::isfinite(stand_sit_kd_filter_tau) ||
            stand_sit_kd_filter_tau < 0.0) {
            ROS_ERROR("[Cfg] stand_sit_kd_filter_tau must be >= 0");
            return false;
        }
        if (tn_curve_enabled &&
            (curve_param_a >= 0.0 || curve_param_b >= 0.0 ||
             curve_param_c <= 0.0 || max_torque <= 0.0 ||
             max_velocity <= 0.0 || saturation_effort <= 0.0)) {
            ROS_ERROR("[Cfg] invalid DreamWaQ TN curve parameters");
            return false;
        }
        return true;
    }
};

class RKNNRunner
{
public:
    bool init(const std::string& path, int input_dim, int output_dim)
    {
        destroy();

        std::ifstream file(path, std::ios::binary | std::ios::ate);
        if (!file) {
            ROS_ERROR("[RKNN] cannot open model: %s", path.c_str());
            return false;
        }
        const std::streamoff file_size = file.tellg();
        if (file_size <= 0) {
            ROS_ERROR("[RKNN] model is empty: %s", path.c_str());
            return false;
        }
        file.seekg(0, std::ios::beg);
        std::vector<unsigned char> model(static_cast<size_t>(file_size));
        if (!file.read(
                reinterpret_cast<char*>(model.data()),
                static_cast<std::streamsize>(model.size()))) {
            ROS_ERROR("[RKNN] failed to read model: %s", path.c_str());
            return false;
        }

        int ret = rknn_init(
            &ctx_,
            model.data(),
            static_cast<uint32_t>(model.size()),
            0,
            nullptr
        );
        if (ret < 0) {
            ROS_ERROR("[RKNN] rknn_init failed: %d", ret);
            destroy();
            return false;
        }

        rknn_input_output_num io{};
        ret = rknn_query(ctx_, RKNN_QUERY_IN_OUT_NUM, &io, sizeof(io));
        if (ret < 0 || io.n_input != 1 || io.n_output != 1) {
            ROS_ERROR(
                "[RKNN] fused DreamWaQ model must have one input and one output "
                "(ret=%d, inputs=%u, outputs=%u)",
                ret,
                io.n_input,
                io.n_output
            );
            destroy();
            return false;
        }

        rknn_tensor_attr input_attr{};
        input_attr.index = 0;
        ret = rknn_query(
            ctx_, RKNN_QUERY_INPUT_ATTR, &input_attr, sizeof(input_attr)
        );
        if (ret < 0 || input_attr.n_elems != static_cast<uint32_t>(input_dim)) {
            ROS_ERROR(
                "[RKNN] input element count=%u, expected=%d",
                input_attr.n_elems,
                input_dim
            );
            destroy();
            return false;
        }

        rknn_tensor_attr output_attr{};
        output_attr.index = 0;
        ret = rknn_query(
            ctx_, RKNN_QUERY_OUTPUT_ATTR, &output_attr, sizeof(output_attr)
        );
        if (ret < 0 || output_attr.n_elems != static_cast<uint32_t>(output_dim)) {
            ROS_ERROR(
                "[RKNN] output element count=%u, expected=%d",
                output_attr.n_elems,
                output_dim
            );
            destroy();
            return false;
        }

        input_dim_ = input_dim;
        output_dim_ = output_dim;
        input_.index = 0;
        input_.type = RKNN_TENSOR_FLOAT32;
        input_.fmt = RKNN_TENSOR_NCHW;
        input_.size = static_cast<uint32_t>(input_dim_) * sizeof(float);
        input_.pass_through = 0;
        output_.index = 0;
        output_.want_float = 1;

        ROS_INFO(
            "[RKNN] loaded fused DreamWaQ model: input=%d output=%d "
            "tensor=%s",
            input_dim_,
            output_dim_,
            input_attr.name
        );
        return true;
    }

    bool run(const float* input, float* output)
    {
        if (!ctx_) {
            return false;
        }
        input_.buf = const_cast<float*>(input);
        int ret = rknn_inputs_set(ctx_, 1, &input_);
        if (ret < 0) {
            ROS_ERROR_THROTTLE(1.0, "[RKNN] rknn_inputs_set failed: %d", ret);
            return false;
        }
        ret = rknn_run(ctx_, nullptr);
        if (ret < 0) {
            ROS_ERROR_THROTTLE(1.0, "[RKNN] rknn_run failed: %d", ret);
            return false;
        }
        ret = rknn_outputs_get(ctx_, 1, &output_, nullptr);
        if (ret < 0) {
            ROS_ERROR_THROTTLE(1.0, "[RKNN] rknn_outputs_get failed: %d", ret);
            return false;
        }

        const bool valid = output_.buf != nullptr;
        if (valid) {
            std::memcpy(
                output,
                output_.buf,
                static_cast<size_t>(output_dim_) * sizeof(float)
            );
        }
        rknn_outputs_release(ctx_, 1, &output_);
        if (!valid) {
            ROS_ERROR_THROTTLE(1.0, "[RKNN] output buffer is null");
        }
        return valid;
    }

    ~RKNNRunner()
    {
        destroy();
    }

private:
    void destroy()
    {
        if (ctx_) {
            rknn_destroy(ctx_);
            ctx_ = 0;
        }
        input_ = rknn_input{};
        output_ = rknn_output{};
        input_dim_ = 0;
        output_dim_ = 0;
    }

    rknn_context ctx_{0};
    rknn_input input_{};
    rknn_output output_{};
    int input_dim_{0};
    int output_dim_{0};
};

class DeployNode
{
public:
    DeployNode(ros::NodeHandle& nh, ros::NodeHandle& private_nh)
        : nh_(nh), private_nh_(private_nh)
    {}

    bool init()
    {
        if (!cfg_.loadFromRos(private_nh_)) {
            return false;
        }

        ROS_INFO("[Deploy] creating livelybot_serial::robot");
        robot_ = std::make_shared<livelybot_serial::robot>();
        if (static_cast<int>(robot_->Motors.size()) != cfg_.num_actions) {
            ROS_ERROR(
                "[Deploy] motor count=%zu, expected=%d",
                robot_->Motors.size(),
                cfg_.num_actions
            );
            return false;
        }

        if (!rknn_.init(
                cfg_.policy_path_full,
                cfg_.policy_input_dim(),
                cfg_.num_actions)) {
            return false;
        }

        const int n = cfg_.num_actions;
        q_.assign(n, 0.0);
        dq_.assign(n, 0.0);
        target_q_ = cfg_.default_angles;
        stand_start_q_.assign(n, 0.0);
        sit_start_q_.assign(n, 0.0);
        filtered_motor_dq_.assign(n, 0.0);
        history_obs_.assign(cfg_.policy_input_dim(), 0.0f);
        last_action_.assign(n, 0.0f);

        state_.store(static_cast<int>(State::IDLE));
        traj_t0_ = ros::Time::now();
        kd_filter_last_t_ = traj_t0_;

        sub_imu_ = nh_.subscribe("/imu/data", 1, &DeployNode::onImu, this);
        sub_joy_ = nh_.subscribe("/joy_msg", 2, &DeployNode::onJoy, this);
        sub_cmd_ = nh_.subscribe("/cmd_vel", 5, &DeployNode::onCmdVel, this);
        pub_state_ = nh_.advertise<sensor_msgs::JointState>("qd_motor_state", 10);
        pub_target_ = nh_.advertise<sensor_msgs::JointState>("qd_motor_target", 10);

        ROS_INFO(
            "[Deploy] DreamWaQ ri_4438 ready: obs=45 history=5 "
            "input=225 actions=12, stand_sit_kd_filter=%s tau=%.3fs",
            cfg_.stand_sit_kd_filter_enabled ? "on" : "off",
            cfg_.stand_sit_kd_filter_tau
        );
        int control_type = -1;
        if (nh_.getParam("robot/control_type", control_type)) {
            ROS_INFO(
                "[Deploy] motor commands use control_type=%d dispatch",
                control_type
            );
        } else {
            ROS_WARN(
                "[Deploy] robot/control_type is unavailable; "
                "motor SDK dispatch will decide the command mode"
            );
        }
        return true;
    }

    void start()
    {
        running_.store(true);
        pd_thread_ = std::thread(&DeployNode::pdLoop, this);
        rl_thread_ = std::thread(&DeployNode::rlLoop, this);
        log_thread_ = std::thread(&DeployNode::logLoop, this);
        ROS_INFO("[Deploy] started in IDLE");
    }

    void stop()
    {
        running_.store(false);
        if (pd_thread_.joinable()) {
            pd_thread_.join();
        }
        if (rl_thread_.joinable()) {
            rl_thread_.join();
        }
        if (log_thread_.joinable()) {
            log_thread_.join();
        }
        if (robot_) {
            for (auto* motor : robot_->Motors) {
                motor->stop();
            }
            robot_->motor_send_2();
        }
        ROS_INFO("[Deploy] stopped");
    }

private:
    void onImu(const sensor_msgs::Imu::ConstPtr& msg)
    {
        std::lock_guard<std::mutex> lock(imu_mtx_);
        ang_vel_[0] = msg->angular_velocity.x;
        ang_vel_[1] = msg->angular_velocity.y;
        ang_vel_[2] = msg->angular_velocity.z;

        double qw = msg->orientation.w;
        double qx = msg->orientation.x;
        double qy = msg->orientation.y;
        double qz = msg->orientation.z;
        const double norm = std::sqrt(qw * qw + qx * qx + qy * qy + qz * qz);
        if (norm < 1e-8) {
            ROS_WARN_THROTTLE(2.0, "[IMU] received a zero quaternion");
            qw = 1.0;
            qx = qy = qz = 0.0;
        } else {
            qw /= norm;
            qx /= norm;
            qy /= norm;
            qz /= norm;
        }

        // Same projected-gravity convention as quat_rotate_inverse([0, 0, -1])
        // in DreamWaQ: an upright robot produces [0, 0, -1].
        gravity_[0] = 2.0 * (-qz * qx + qw * qy);
        gravity_[1] = -2.0 * (qz * qy + qw * qx);
        gravity_[2] = 1.0 - 2.0 * (qw * qw + qz * qz);
    }

    void onCmdVel(const geometry_msgs::Twist::ConstPtr& msg)
    {
        std::lock_guard<std::mutex> lock(cmd_mtx_);
        cmd_[0] = std::clamp(
            msg->linear.x, -cfg_.cmd_vx_max, cfg_.cmd_vx_max
        );
        cmd_[1] = std::clamp(
            msg->linear.y, -cfg_.cmd_vy_max, cfg_.cmd_vy_max
        );
        cmd_[2] = std::clamp(
            msg->angular.z, -cfg_.cmd_wz_max, cfg_.cmd_wz_max
        );
    }

    void onJoy(const sim2real_msg::Joy::ConstPtr& msg)
    {
        if (msg->center > 0.5) {
            transitionTo(State::IDLE);
            return;
        }

        // Logitech trigger axes are negative when pressed in this setup.
        const bool armed = msg->lt < -0.5 && msg->rt < -0.5;
        if (!armed) {
            lb_latch_ = false;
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
        if (msg->lb > 0.5 && !lb_latch_) {
            lb_latch_ = true;
            const State current = static_cast<State>(state_.load());
            if (current == State::STAND) {
                transitionTo(State::RUN);
            } else if (current == State::RUN) {
                transitionTo(State::STAND);
            } else {
                ROS_WARN(
                    "[Joy] LB ignored in %s; enter STAND first",
                    stateName(current)
                );
            }
        } else if (msg->lb < 0.5) {
            lb_latch_ = false;
        }
    }

    void transitionTo(State target)
    {
        const State current = static_cast<State>(state_.load());
        if (current == target) {
            return;
        }
        if (target == State::RUN && current != State::STAND) {
            ROS_WARN(
                "[FSM] reject %s -> RUN; robot must be in STAND",
                stateName(current)
            );
            return;
        }

        if (target != State::IDLE && !readJointState()) {
            ROS_WARN(
                "[FSM] reject %s -> %s; motor feedback is invalid",
                stateName(current),
                stateName(target)
            );
            return;
        } else if (target == State::IDLE) {
            readJointState();
        }
        std::vector<double> current_q;
        {
            std::lock_guard<std::mutex> lock(joint_mtx_);
            current_q = q_;
        }
        if (target == State::STAND) {
            std::lock_guard<std::mutex> lock(traj_mtx_);
            stand_start_q_ = current_q;
            traj_t0_ = ros::Time::now();
            resetKdFilter();
        } else if (target == State::SIT) {
            std::lock_guard<std::mutex> lock(traj_mtx_);
            sit_start_q_ = current_q;
            traj_t0_ = ros::Time::now();
            resetKdFilter();
        } else if (target == State::RUN) {
            {
                std::lock_guard<std::mutex> lock(traj_mtx_);
                const double stand_elapsed =
                    (ros::Time::now() - traj_t0_).toSec();
                if (stand_elapsed < cfg_.stand_duration) {
                    ROS_WARN(
                        "[FSM] reject STAND -> RUN; wait %.2fs for stand completion",
                        cfg_.stand_duration - stand_elapsed
                    );
                    return;
                }
            }
            std::lock_guard<std::mutex> lock(rl_mtx_);
            std::fill(history_obs_.begin(), history_obs_.end(), 0.0f);
            std::fill(last_action_.begin(), last_action_.end(), 0.0f);
            std::lock_guard<std::mutex> target_lock(target_mtx_);
            target_q_ = cfg_.default_angles;
        }

        state_.store(static_cast<int>(target));
        ROS_INFO("[FSM] %s -> %s", stateName(current), stateName(target));
    }

    bool parseMotorState(
        int index,
        const motor_back_t* motor_state,
        double& q,
        double& dq
    ) const
    {
        if (motor_state == nullptr ||
            motor_state->time <= 0.0 ||
            motor_state->fault != 0 ||
            !std::isfinite(motor_state->position) ||
            !std::isfinite(motor_state->velocity) ||
            !std::isfinite(motor_state->torque) ||
            motor_state->position == 999.0f ||
            std::abs(static_cast<double>(motor_state->position)) > 50.0 ||
            std::abs(static_cast<double>(motor_state->velocity)) > 100.0) {
            return false;
        }

        q =
            motor_state->position * cfg_.direction[index] +
            cfg_.motor_zero_angles[index];
        dq = motor_state->velocity * cfg_.direction[index];

        constexpr double joint_limit_margin = 0.35;
        return std::isfinite(q) &&
               std::isfinite(dq) &&
               q >= cfg_.joint_lower[index] - joint_limit_margin &&
               q <= cfg_.joint_upper[index] + joint_limit_margin;
    }

    bool readJointState()
    {
        std::vector<double> q_local;
        std::vector<double> dq_local;
        {
            std::lock_guard<std::mutex> lock(joint_mtx_);
            q_local = q_;
            dq_local = dq_;
        }

        bool all_valid = true;
        for (int i = 0; i < cfg_.num_actions; ++i) {
            auto* motor_state = robot_->Motors[i]->get_current_motor_state();
            double q = 0.0;
            double dq = 0.0;
            if (!parseMotorState(i, motor_state, q, dq)) {
                all_valid = false;
                ROS_WARN_THROTTLE(
                    1.0,
                    "[Feedback] motor %d state invalid; keeping last joint state",
                    i
                );
                continue;
            }
            q_local[i] = q;
            dq_local[i] = dq;
        }

        {
            std::lock_guard<std::mutex> lock(joint_mtx_);
            q_ = q_local;
            dq_ = dq_local;
        }
        return all_valid;
    }

    static double smoothStep(double value)
    {
        const double t = std::clamp(value, 0.0, 1.0);
        return t * t * (3.0 - 2.0 * t);
    }

    void pdLoop()
    {
        ros::Rate rate(cfg_.pd_hz);
        while (ros::ok() && running_.load()) {
            const State state = static_cast<State>(state_.load());
            readJointState();
            updateFilteredMotorVelocity();

            switch (state) {
                case State::IDLE:
                    for (auto* motor : robot_->Motors) {
                        motor->fresh_cmd_int16(
                            0.0f,
                            0.0f,
                            0.0f,
                            0.0f,
                            0.0f,
                            0.0f,
                            0.0f,
                            0.0f,
                            0.0f
                        );
                    }
                    break;
                case State::STAND:
                    interpAndCommand(cfg_.default_angles, cfg_.stand_duration);
                    break;
                case State::SIT:
                    interpAndCommand(cfg_.sit_angles, cfg_.sit_duration);
                    break;
                case State::RUN: {
                    std::vector<double> target;
                    {
                        std::lock_guard<std::mutex> lock(target_mtx_);
                        target = target_q_;
                    }
                    sendUrdfTargets(
                        target,
                        cfg_.policy_kp,
                        cfg_.policy_kd,
                        false
                    );
                    break;
                }
            }

            robot_->motor_send_2();
            rate.sleep();
        }
    }

    void interpAndCommand(
        const std::vector<double>& target,
        double duration
    )
    {
        const State state = static_cast<State>(state_.load());
        {
            std::lock_guard<std::mutex> lock(traj_mtx_);
            const ros::Time now = ros::Time::now();
            const double elapsed = (now - traj_t0_).toSec();
            const double alpha = smoothStep(elapsed / std::max(duration, 1e-3));
            const std::vector<double>& start =
                state == State::STAND ? stand_start_q_ : sit_start_q_;

            std::vector<double> raw_target(cfg_.num_actions);
            for (int i = 0; i < cfg_.num_actions; ++i) {
                raw_target[i] =
                    start[i] * (1.0 - alpha) + target[i] * alpha;
            }

            {
                std::lock_guard<std::mutex> target_lock(target_mtx_);
                target_q_ = raw_target;
            }
            sendUrdfTargets(
                raw_target,
                cfg_.stand_sit_kp,
                cfg_.stand_sit_kd,
                cfg_.stand_sit_kd_filter_enabled
            );
        }
    }

    void updateFilteredMotorVelocity()
    {
        std::vector<double> dq_local;
        {
            std::lock_guard<std::mutex> lock(joint_mtx_);
            dq_local = dq_;
        }

        const ros::Time now = ros::Time::now();
        std::lock_guard<std::mutex> lock(kd_filter_mtx_);
        if (!kd_filter_initialized_) {
            for (int i = 0; i < cfg_.num_actions; ++i) {
                filtered_motor_dq_[i] =
                    dq_local[i] * cfg_.direction[i];
            }
            kd_filter_last_t_ = now;
            kd_filter_initialized_ = true;
            return;
        }

        double dt = (now - kd_filter_last_t_).toSec();
        if (!std::isfinite(dt) || dt < 0.0) {
            dt = 0.0;
        }
        dt = std::min(dt, 0.05);
        const double filter_alpha =
            cfg_.stand_sit_kd_filter_tau > 0.0
                ? 1.0 -
                      std::exp(-dt / cfg_.stand_sit_kd_filter_tau)
                : 1.0;

        for (int i = 0; i < cfg_.num_actions; ++i) {
            const double motor_dq = dq_local[i] * cfg_.direction[i];
            filtered_motor_dq_[i] +=
                filter_alpha * (motor_dq - filtered_motor_dq_[i]);
        }
        kd_filter_last_t_ = now;
    }

    void resetKdFilter()
    {
        std::lock_guard<std::mutex> lock(kd_filter_mtx_);
        std::fill(filtered_motor_dq_.begin(), filtered_motor_dq_.end(), 0.0);
        kd_filter_last_t_ = ros::Time::now();
        kd_filter_initialized_ = false;
    }

    void sendUrdfTargets(
        const std::vector<double>& urdf_target,
        const std::vector<double>& kp,
        const std::vector<double>& kd,
        bool use_filtered_kd
    )
    {
        constexpr double friction_deadband = 1e-3;
        std::vector<double> dq_local;
        {
            std::lock_guard<std::mutex> lock(joint_mtx_);
            dq_local = dq_;
        }
        std::vector<double> filtered_dq_local;
        if (use_filtered_kd) {
            std::lock_guard<std::mutex> lock(kd_filter_mtx_);
            filtered_dq_local = filtered_motor_dq_;
        }
        for (int i = 0; i < cfg_.num_actions; ++i) {
            const double target = std::clamp(
                urdf_target[i], cfg_.joint_lower[i], cfg_.joint_upper[i]
            );
            const double motor_target =
                (target - cfg_.motor_zero_angles[i]) * cfg_.direction[i];
            const double motor_dq = dq_local[i] * cfg_.direction[i];

            double torque_ff = 0.0;
            if (kp[i] > 0.0 || kd[i] > 0.0) {
                torque_ff = -cfg_.joint_damping[i] * motor_dq;
                if (std::abs(motor_dq) > friction_deadband) {
                    torque_ff -=
                        cfg_.joint_frictionloss[i] *
                        std::copysign(1.0, motor_dq);
                }
                if (use_filtered_kd) {
                    // Keep the motor's internal Kd at zero and provide the
                    // same damping from a filtered velocity measurement.
                    torque_ff -= kd[i] * filtered_dq_local[i];
                }
            }
            // Respect robot/control_type. For ri_4438 this selects the
            // firmware's 0xB0 PVT mode instead of hard-coding legacy 0x93.
            robot_->Motors[i]->fresh_cmd_int16(
                static_cast<float>(motor_target),
                0.0f,
                static_cast<float>(torque_ff),
                static_cast<float>(kp[i]),
                0.0f,
                static_cast<float>(use_filtered_kd ? 0.0 : kd[i]),
                0.0f,
                0.0f,
                0.0f
            );
        }
    }

    void rlLoop()
    {
        ros::Rate rate(cfg_.rl_hz);
        std::vector<float> current_obs(cfg_.num_one_step_obs, 0.0f);
        std::vector<float> action(cfg_.num_actions, 0.0f);
        std::vector<float> history_copy(cfg_.policy_input_dim(), 0.0f);

        while (ros::ok() && running_.load()) {
            if (static_cast<State>(state_.load()) != State::RUN) {
                rate.sleep();
                continue;
            }

            double cmd_local[3];
            double angular_velocity_local[3];
            double gravity_local[3];
            {
                std::lock_guard<std::mutex> lock(cmd_mtx_);
                std::memcpy(cmd_local, cmd_, sizeof(cmd_));
            }
            {
                std::lock_guard<std::mutex> lock(imu_mtx_);
                std::memcpy(
                    angular_velocity_local,
                    ang_vel_,
                    sizeof(ang_vel_)
                );
                std::memcpy(gravity_local, gravity_, sizeof(gravity_));
            }

            std::vector<double> q_local;
            std::vector<double> dq_local;
            {
                std::lock_guard<std::mutex> lock(joint_mtx_);
                q_local = q_;
                dq_local = dq_;
            }

            current_obs[0] =
                static_cast<float>(angular_velocity_local[0] * cfg_.ang_vel_scale);
            current_obs[1] =
                static_cast<float>(angular_velocity_local[1] * cfg_.ang_vel_scale);
            current_obs[2] =
                static_cast<float>(angular_velocity_local[2] * cfg_.ang_vel_scale);
            current_obs[3] = static_cast<float>(gravity_local[0]);
            current_obs[4] = static_cast<float>(gravity_local[1]);
            current_obs[5] = static_cast<float>(gravity_local[2]);
            current_obs[6] =
                static_cast<float>(cmd_local[0] * cfg_.cmd_scale[0]);
            current_obs[7] =
                static_cast<float>(cmd_local[1] * cfg_.cmd_scale[1]);
            current_obs[8] =
                static_cast<float>(cmd_local[2] * cfg_.cmd_scale[2]);

            {
                std::lock_guard<std::mutex> lock(rl_mtx_);
                for (int i = 0; i < cfg_.num_actions; ++i) {
                    current_obs[9 + i] = static_cast<float>(
                        (q_local[i] - cfg_.default_angles[i]) *
                        cfg_.dof_pos_scale
                    );
                    current_obs[21 + i] = static_cast<float>(
                        dq_local[i] * cfg_.dof_vel_scale
                    );
                    current_obs[33 + i] = last_action_[i];
                }

                const float clip = static_cast<float>(cfg_.clip_obs);
                for (float& value : current_obs) {
                    value = std::clamp(value, -clip, clip);
                }

                // Training and sim2sim use an oldest-to-newest history. The
                // current observation is always the final 45 values.
                std::copy(
                    history_obs_.begin() + cfg_.num_one_step_obs,
                    history_obs_.end(),
                    history_obs_.begin()
                );
                std::copy(
                    current_obs.begin(),
                    current_obs.end(),
                    history_obs_.end() - cfg_.num_one_step_obs
                );
                history_copy = history_obs_;
            }

            if (!rknn_.run(history_copy.data(), action.data())) {
                rate.sleep();
                continue;
            }

            const float action_clip = static_cast<float>(cfg_.clip_action);
            std::vector<double> new_target(cfg_.num_actions);
            for (int i = 0; i < cfg_.num_actions; ++i) {
                action[i] = std::clamp(action[i], -action_clip, action_clip);
                new_target[i] =
                    static_cast<double>(action[i]) * cfg_.action_scale +
                    cfg_.default_angles[i];
            }

            {
                std::lock_guard<std::mutex> lock(rl_mtx_);
                last_action_ = action;
            }
            {
                std::lock_guard<std::mutex> lock(target_mtx_);
                target_q_ = new_target;
            }
            rate.sleep();
        }
    }

    void logLoop()
    {
        ros::Rate rate(10.0);
        while (ros::ok() && running_.load()) {
            sensor_msgs::JointState state_msg;
            sensor_msgs::JointState target_msg;
            state_msg.header.stamp = ros::Time::now();
            target_msg.header.stamp = state_msg.header.stamp;

            std::vector<double> q_local;
            std::vector<double> dq_local;
            std::vector<double> target_local;
            {
                std::lock_guard<std::mutex> lock(joint_mtx_);
                q_local = q_;
                dq_local = dq_;
            }
            {
                std::lock_guard<std::mutex> lock(target_mtx_);
                target_local = target_q_;
            }

            state_msg.name = cfg_.joint_names;
            target_msg.name = cfg_.joint_names;
            state_msg.position = q_local;
            state_msg.velocity = dq_local;
            target_msg.position = target_local;
            pub_state_.publish(state_msg);
            pub_target_.publish(target_msg);
            rate.sleep();
        }
    }

    ros::NodeHandle nh_;
    ros::NodeHandle private_nh_;
    Cfg cfg_;
    std::shared_ptr<livelybot_serial::robot> robot_;
    RKNNRunner rknn_;

    std::atomic<int> state_{static_cast<int>(State::IDLE)};
    std::atomic<bool> running_{false};
    bool lb_latch_{false};

    std::mutex imu_mtx_;
    double ang_vel_[3]{0.0, 0.0, 0.0};
    double gravity_[3]{0.0, 0.0, -1.0};
    std::mutex cmd_mtx_;
    double cmd_[3]{0.0, 0.0, 0.0};
    std::mutex joint_mtx_;
    std::vector<double> q_;
    std::vector<double> dq_;

    std::mutex target_mtx_;
    std::vector<double> target_q_;
    std::mutex rl_mtx_;
    std::vector<float> history_obs_;
    std::vector<float> last_action_;

    std::mutex traj_mtx_;
    std::vector<double> stand_start_q_;
    std::vector<double> sit_start_q_;
    std::vector<double> filtered_motor_dq_;
    ros::Time traj_t0_;
    ros::Time kd_filter_last_t_;
    std::mutex kd_filter_mtx_;
    bool kd_filter_initialized_{false};

    ros::Subscriber sub_imu_;
    ros::Subscriber sub_joy_;
    ros::Subscriber sub_cmd_;
    ros::Publisher pub_state_;
    ros::Publisher pub_target_;
    std::thread pd_thread_;
    std::thread rl_thread_;
    std::thread log_thread_;
};

}  // namespace qd

int main(int argc, char** argv)
{
    ros::init(argc, argv, "quadruped_deploy_node");
    ros::NodeHandle nh;
    ros::NodeHandle private_nh("~");

    qd::DeployNode node(nh, private_nh);
    if (!node.init()) {
        ROS_ERROR("[Deploy] initialization failed");
        return 1;
    }
    node.start();

    ros::AsyncSpinner spinner(2);
    spinner.start();
    ros::waitForShutdown();

    node.stop();
    return 0;
}

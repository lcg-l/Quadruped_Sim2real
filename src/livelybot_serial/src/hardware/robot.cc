#include "livelybot_serial/hardware/robot.h"

#include "livelybot_serial/hardware/bounded_retry.h"
#include "livelybot_serial/hardware/serial_port_binding.h"

#include <climits>
#include <cstdlib>
#include <dirent.h>
#include <sys/stat.h>
#include <unistd.h>



namespace livelybot_serial
{
    robot::robot(const rclcpp::Node::SharedPtr& node, bool stop_on_shutdown)
        : n(node), stop_on_shutdown_(stop_on_shutdown)
    {
        bool params_ok = true;
        if (quadruped_common::get_param(n, "robot/Seial_baudrate", Seial_baudrate))
        {
            // 保留的代码示例（当前未启用）：
            // RCLCPP_INFO(rclcpp::get_logger("livelybot_serial"), "Got params seial_baudrate: %s",seial_baudrate.c_str());
        }
        else
        {
            RCLCPP_ERROR(rclcpp::get_logger("livelybot_serial"), "Faile to get params seial_baudrate");
            params_ok = false;
        }
        if (quadruped_common::get_param(n, "robot/robot_name", robot_name))
        {
            // 保留的代码示例（当前未启用）：
            // RCLCPP_INFO(rclcpp::get_logger("livelybot_serial"), "Got params robot_name: %s",robot_name.c_str());
        }
        else
        {
            RCLCPP_ERROR(rclcpp::get_logger("livelybot_serial"), "Faile to get params robot_name");
            params_ok = false;
        }
        if (quadruped_common::get_param(n, "robot/CANboard_num", CANboard_num))
        {
            // 保留的代码示例（当前未启用）：
            // RCLCPP_INFO(rclcpp::get_logger("livelybot_serial"), "Got params CANboard_num: %d",CANboard_num);
        }
        else
        {
            RCLCPP_ERROR(rclcpp::get_logger("livelybot_serial"), "Faile to get params CANboard_num");
            params_ok = false;
        }

        if (!quadruped_common::get_param(n, "robot/Serial_Type", Serial_Type))
        {
            RCLCPP_WARN(rclcpp::get_logger("livelybot_serial"), "robot/Serial_Type is not set; using explicit stable serial bindings");
            Serial_Type.clear();
        }

        if (quadruped_common::get_param(n, "robot/control_type", control_type))
        {

        }
        else
        {
            RCLCPP_ERROR(rclcpp::get_logger("livelybot_serial"), "Faile to get params control_type");
            params_ok = false;
        }


        if (quadruped_common::get_param(n, "robot/imu_limt_flag", imu_limt_flag))
        {
            if (imu_limt_flag != false)
            {
                RCLCPP_INFO(rclcpp::get_logger("livelybot_serial"), "IMU needs to be enabled");
                imu_sub = n->create_subscription<sensor_msgs::msg::Imu>("/imu/data", rclcpp::SensorDataQoS(), std::bind(&robot::imuCallback, this, std::placeholders::_1));
            }
        }
        else
        {
            RCLCPP_ERROR(rclcpp::get_logger("livelybot_serial"), "Faile to get params imu_limt_flag");
            params_ok = false;
        }

        if (!quadruped_common::get_param(n, "robot/imu_dir", imu_dir))
        {
            RCLCPP_ERROR(rclcpp::get_logger("livelybot_serial"), "Faile to get params imu_dir");
            params_ok = false;
        }

        if (quadruped_common::get_param(n, "robot/imu_limt_num", imu_limt_num))
        {
            if (imu_limt_num < 0.0f || imu_limt_num > 1.57f)
            {
                RCLCPP_ERROR(rclcpp::get_logger("livelybot_serial"), "The value of imu_limt_num must be in [0, 1.57]");
                params_ok = false;
            }
        }
        else
        {
            RCLCPP_ERROR(rclcpp::get_logger("livelybot_serial"), "Faile to get params imu_limt_num");
            params_ok = false;
        }

        if (quadruped_common::get_param(n, "robot/motor_timeout_ms", motor_timeout_ms))
        {
            if (motor_timeout_ms < 0 || motor_timeout_ms > 32760)
            {
                RCLCPP_ERROR(rclcpp::get_logger("livelybot_serial"), "The value of motor_timeout_ms is out of the valid range [0, 32760]");
                params_ok = false;
            }
        }
        else
        {
            RCLCPP_ERROR(rclcpp::get_logger("livelybot_serial"), "Faile to get params motor_timeout_ms");
            params_ok = false;
        }

        if (CANboard_num <= 0 || Seial_baudrate <= 0)
        {
            RCLCPP_ERROR(rclcpp::get_logger("livelybot_serial"), "Invalid serial/CAN board configuration");
            params_ok = false;
        }

        if (!params_ok)
        {
            topology_error_ = "robot parameter validation failed";
            fault_latched_.store(true);
            topology_ready_.store(false);
            return;
        }

        RCLCPP_INFO(rclcpp::get_logger("livelybot_serial"), "\033[1;32mGot params SDK_version: v%s\033[0m", SDK_version2.c_str());
        RCLCPP_INFO(rclcpp::get_logger("livelybot_serial"), "\033[1;32mThe robot name is %s\033[0m", robot_name.c_str());
        RCLCPP_INFO(rclcpp::get_logger("livelybot_serial"), "\033[1;32mThe robot has %d CANboards\033[0m", CANboard_num);
        if (!rebuild_topology())
        {
            RCLCPP_ERROR(rclcpp::get_logger("livelybot_serial"), "Robot topology initialization failed: %s", topology_error_.c_str());
            return;
        }

        publish_joint_state=1;
        joint_state_pub_ = n->create_publisher<sensor_msgs::msg::JointState>("error_joint_states", 10);
        pub_thread_ = std::thread(&robot::publishJointStates, this);

        rclcpp::sleep_for(std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::duration<double>(0.1)));

        error_check_thread_ = std::thread(&robot::check_error, this);

        RCLCPP_INFO(rclcpp::get_logger("livelybot_serial"), "\033[1;32mThe robot has %ld motors\033[0m", motor_count());
        RCLCPP_INFO(rclcpp::get_logger("livelybot_serial"), "robot init");
    }
    robot::~robot()
    {
        error_check_running_.store(false);
        if (error_check_thread_.joinable())
        {
            error_check_thread_.join();
        }

        // 发布线程只读取值快照，但仍需在释放最终拓扑前停止，保证关闭流程确定有序。
        publish_joint_state.store(false);
        if (pub_thread_.joinable())
        {
            pub_thread_.join();
        }

        // 对象销毁时只需要执行有时间界限的 MODE_STOP 操作。拓扑释放后不再发送复位命令，也不得阻塞在 tcdrain() 中。
        if (stop_on_shutdown_ && topology_ready_.load())
        {
            stop_and_flush(3U);
        }

        std::lock_guard<std::mutex> tx_lock(tx_mutex_);
        std::unique_lock<std::shared_mutex> topology_lock(topology_mutex_);
        topology_ready_.store(false);
        clear_topology_unlocked();
    }

    void robot::imuCallback(const sensor_msgs::msg::Imu::ConstSharedPtr& msg)
    {
        const double w = msg->orientation.w;
        const double x = msg->orientation.x;
        const double y = msg->orientation.y;
        const double z = msg->orientation.z;

        const double sinr_cosp = 2 * (w * x + y * z);
        const double cosr_cosp = 1 - 2 * (x * x + y * y);
        const float new_roll = std::atan2(sinr_cosp, cosr_cosp);

        const double sinp = 2 * (w * y - z * x);
        float new_pitch = 0.0f;
        if (std::abs(sinp) >= 1)
        {
            new_pitch = std::copysign(M_PI / 2, sinp);
        }
        else
        {
            new_pitch = std::asin(sinp);
        }
        std::lock_guard<std::mutex> imu_lock(imu_mutex_);
        roll = new_roll;
        pitch = new_pitch;
    }

    void robot::publishJointStates()
    {
        rclcpp::WallRate rate(10);
        while (publish_joint_state && rclcpp::ok())
        {
            sensor_msgs::msg::JointState joint_state_msg;

            // 填充关节状态消息。
            joint_state_msg.header.stamp = quadruped_common::system_now();

            std::vector<motor_feedback_snapshot> snapshots;
            if (!get_motor_feedback_snapshots(snapshots))
            {
                rate.sleep();
                continue;
            }
            for (const motor_feedback_snapshot& snapshot : snapshots)
            {
                joint_state_msg.name.push_back(snapshot.name);
                rclcpp::Time  now_time= quadruped_common::system_now();
                if(now_time.seconds()-snapshot.state.time>0.1)
                {
                    joint_state_msg.position.push_back(-999);
                    joint_state_msg.velocity.push_back(0);
                    joint_state_msg.effort.push_back(0);
                }
                else
                {
                    joint_state_msg.position.push_back(snapshot.state.position);
                    joint_state_msg.velocity.push_back(snapshot.state.velocity);
                    joint_state_msg.effort.push_back(snapshot.state.torque);
                }
            }
            // 发布关节状态消息。
            joint_state_pub_->publish(joint_state_msg);

            // 休眠以维持循环频率。
            rate.sleep();
        }
    }
    void robot::detect_motor_limit()
    {
        // 电机正常运行时检测是否超过限位，停机之后不检测
        if(!motor_position_limit_flag && !motor_torque_limit_flag)
        {
            std::vector<motor_feedback_snapshot> snapshots;
            if (!get_motor_feedback_snapshots(snapshots))
            {
                return;
            }
            for (const motor_feedback_snapshot& snapshot : snapshots)
            {
                if(snapshot.position_limit)
                {
                    RCLCPP_ERROR(rclcpp::get_logger("livelybot_serial"), "robot pos limit, motor stop.");
                    set_stop();
                    motor_position_limit_flag.store(snapshot.position_limit);
                    break;
                }

                if(snapshot.torque_limit)
                {
                    RCLCPP_ERROR(rclcpp::get_logger("livelybot_serial"), "robot torque limit, motor stop.");
                    set_stop();
                    motor_torque_limit_flag.store(snapshot.torque_limit);
                    break;
                }
            }
        }
    }


    bool robot::imu_limt()
    {
        float roll_err = 0.0f;
        float current_roll = 0.0f;
        float current_pitch = 0.0f;

        if (imu_limt_flag != true)
        {
            return true;
        }

        {
            std::lock_guard<std::mutex> imu_lock(imu_mutex_);
            current_roll = roll;
            current_pitch = pitch;
        }

        if (imu_dir == true)
        {
            roll_err = fabs(current_roll - 0.0f);
        }
        else
        {
            if(current_roll < 0)
            {
                roll_err = current_roll + 3.14;
            }
            else
            {
                roll_err = 3.14 - current_roll;
            }
        }

        if (roll_err > imu_limt_num || current_pitch > imu_limt_num)
        {
            return false;
        }

        return true;
    }


    bool robot::motor_send_2()
    {
        std::unique_lock<std::mutex> tx_lock(tx_mutex_, std::try_to_lock);
        if (!tx_lock.owns_lock())
        {
            return false;
        }
        std::shared_lock<std::shared_mutex> topology_lock(topology_mutex_,
                                                            std::try_to_lock);
        if (!topology_lock.owns_lock())
        {
            return false;
        }
        return motor_send_2_unlocked();
    }

    bool robot::motor_send_2_unlocked()
    {
        if (!topology_ready_.load() || fault_latched_.load())
        {
            return false;
        }
        bool all_ok = !CANboards.empty() && !CANPorts.empty() && !Motors.empty();
        if (imu_limt() == false)
        {
            for (motor *m : Motors)
            {
                if (m != nullptr)
                {
                    const motor_back_t feedback = m->get_feedback_snapshot();
                    m->pos_vel_tqe_kp_kd(feedback.position, 0, 0, 10, 1);
                }
            }
        }

        if(!motor_position_limit_flag && !motor_torque_limit_flag)
        {
            for (canboard &cb : CANboards)
            {
                if (!topology_ready_.load() || fault_latched_.load())
                {
                    return false;
                }
                if (!cb.motor_send_2())
                {
                    all_ok = false;
                }
            }
        }
        else
        {
            all_ok = false;
        }
        return all_ok;
    }

    bool robot::is_initialized() const
    {
        return topology_ready_.load() && !fault_latched_.load() && motor_count() > 0U;
    }

    std::string robot::last_error() const
    {
        std::shared_lock<std::shared_mutex> topology_lock(topology_mutex_);
        return topology_error_;
    }

    bool robot::topology_ready() const
    {
        return topology_ready_.load() && !fault_latched_.load();
    }

    std::uint64_t robot::topology_generation() const
    {
        return topology_generation_.load();
    }

    std::size_t robot::motor_count() const
    {
        std::shared_lock<std::shared_mutex> topology_lock(topology_mutex_,
                                                            std::try_to_lock);
        if (!topology_lock.owns_lock())
        {
            return 0U;
        }
        return topology_ready_.load() && !fault_latched_.load() ? Motors.size() : 0U;
    }

    bool robot::get_motor_feedback_snapshot(
        const std::size_t index, motor_feedback_snapshot& snapshot) const
    {
        std::shared_lock<std::shared_mutex> topology_lock(topology_mutex_,
                                                            std::try_to_lock);
        if (!topology_lock.owns_lock())
        {
            return false;
        }
        if (!topology_ready_.load() || fault_latched_.load() || index >= Motors.size() ||
            Motors[index] == nullptr)
        {
            return false;
        }

        motor* const target = Motors[index];
        snapshot.index = index;
        snapshot.id = target->get_motor_id();
        snapshot.canboard = target->get_motor_belong_canboard();
        snapshot.canport = target->get_motor_belong_canport();
        snapshot.name = target->get_motor_name();
        snapshot.state = target->get_feedback_snapshot(
            &snapshot.receive_sequence, &snapshot.received_monotonic_seconds);
        snapshot.version = target->get_version_snapshot();
        snapshot.position_limit = target->pos_limit_flag.load();
        snapshot.torque_limit = target->tor_limit_flag.load();
        return true;
    }

    bool robot::get_motor_feedback_snapshots(
        std::vector<motor_feedback_snapshot>& snapshots) const
    {
        snapshots.clear();
        std::shared_lock<std::shared_mutex> topology_lock(topology_mutex_,
                                                            std::try_to_lock);
        if (!topology_lock.owns_lock())
        {
            return false;
        }
        if (!topology_ready_.load() || fault_latched_.load())
        {
            return false;
        }

        snapshots.reserve(Motors.size());
        for (std::size_t index = 0U; index < Motors.size(); ++index)
        {
            motor* const target = Motors[index];
            if (target == nullptr)
            {
                snapshots.clear();
                return false;
            }
            motor_feedback_snapshot snapshot;
            snapshot.index = index;
            snapshot.id = target->get_motor_id();
            snapshot.canboard = target->get_motor_belong_canboard();
            snapshot.canport = target->get_motor_belong_canport();
            snapshot.name = target->get_motor_name();
            snapshot.state = target->get_feedback_snapshot(
                &snapshot.receive_sequence, &snapshot.received_monotonic_seconds);
            snapshot.version = target->get_version_snapshot();
            snapshot.position_limit = target->pos_limit_flag.load();
            snapshot.torque_limit = target->tor_limit_flag.load();
            snapshots.push_back(std::move(snapshot));
        }
        return true;
    }

    bool robot::send_motor_pd_commands(
        const motor_pd_command* commands, const std::size_t count,
        const std::uint64_t expected_topology_generation)
    {
        // 沿用停止、查询、重连路径的锁顺序。不要调用公共设置接口或 motor_send_2()，它们会再次获取 tx_mutex_。
        std::unique_lock<std::mutex> tx_lock(tx_mutex_);
        std::shared_lock<std::shared_mutex> topology_lock(topology_mutex_);
        if (commands == nullptr || count == 0U || count != Motors.size() ||
            control_type != 12 || !topology_ready_.load() || fault_latched_.load() ||
            expected_topology_generation != topology_generation_.load() ||
            motor_position_limit_flag.load() || motor_torque_limit_flag.load())
        {
            return false;
        }

        // 写入任何端口命令槽之前，先验证并拒绝整批无效命令。
        for (std::size_t i = 0U; i < count; ++i)
        {
            const motor_pd_command& command = commands[i];
            if (Motors[i] == nullptr || !std::isfinite(command.position) ||
                !std::isfinite(command.velocity) || !std::isfinite(command.torque) ||
                !std::isfinite(command.kp) || !std::isfinite(command.kd) ||
                command.kp < 0.0F || command.kd < 0.0F)
            {
                return false;
            }
        }
        for (std::size_t i = 0U; i < count; ++i)
        {
            const motor_pd_command& command = commands[i];
            Motors[i]->fresh_cmd_int16(command.position, command.velocity,
                                      command.torque, command.kp, 0.0F,
                                      command.kd, 0.0F, 0.0F, 0.0F);
        }
        if (expected_topology_generation != topology_generation_.load())
        {
            return false;
        }
        // 实际按顺序写入各端口；返回 false 时可能已经部分发送。调用者必须走现有故障停机路径。
        return motor_send_2_unlocked();
    }

    int robot::serial_pid_vid(const char *name, int *pid, int *vid)
    {
        if (name == nullptr || pid == nullptr || vid == nullptr)
        {
            RCLCPP_ERROR(rclcpp::get_logger("livelybot_serial"), "serial_pid_vid received a null argument");
            return -1;
        }

        *pid = 0;
        *vid = 0;
        struct sp_port *port = nullptr;
        const auto lookup_result = sp_get_port_by_name(name, &port);
        if (lookup_result != SP_OK || port == nullptr)
        {
            RCLCPP_WARN(rclcpp::get_logger("livelybot_serial"), "Unable to enumerate serial port %s", name);
            if (port != nullptr)
            {
                sp_free_port(port);
            }
            return -1;
        }

        const auto open_result = sp_open(port, SP_MODE_READ);
        int result = 0;
        if (open_result != SP_OK ||
            sp_get_port_usb_vid_pid(port, vid, pid) != SP_OK)
        {
            result = -1;
        }
        if (open_result == SP_OK)
        {
            if (sp_close(port) != SP_OK)
            {
                result = -1;
            }
        }
        sp_free_port(port);
        return result;
    }


    int robot::serial_pid_vid(const char *name)
    {
        if (name == nullptr)
        {
            return -1;
        }

        int pid = 0;
        int vid = 0;
        struct sp_port *port = nullptr;
        const auto lookup_result = sp_get_port_by_name(name, &port);
        if (lookup_result != SP_OK || port == nullptr)
        {
            if (port != nullptr)
            {
                sp_free_port(port);
            }
            return -3;
        }

        const int result = (sp_get_port_usb_vid_pid(port, &vid, &pid) == SP_OK)
                               ? ((pid == 0xFFFF &&
                                   (vid == 0xCAF1 || vid == 0xCAE1)) ? 1 : -1)
                               : -1;
        sp_free_port(port);
        return result;
    }

    std::vector<std::string> robot::list_serial_ports(
        const std::string& full_prefix) const
    {
        std::vector<std::string> ports;
        if (full_prefix.empty() || full_prefix.back() == '/')
        {
            return ports;
        }

        const std::size_t slash = full_prefix.rfind('/');
        if (slash == std::string::npos || slash == 0U)
        {
            return ports;
        }
        const std::string base_path = full_prefix.substr(0U, slash + 1U);
        const std::string prefix = full_prefix.substr(slash + 1U);

        DIR* directory = ::opendir(base_path.c_str());
        if (directory == nullptr)
        {
            return ports;
        }
        while (dirent* entry = ::readdir(directory))
        {
            const std::string name(entry->d_name);
            if (name.compare(0U, prefix.size(), prefix) == 0)
            {
                ports.push_back(base_path + name);
            }
        }
        ::closedir(directory);

        // 保持参考项目的控制器排序，同时消除不同文件系统 readdir 顺序带来的不确定性。
        std::sort(ports.begin(), ports.end());
        std::reverse(ports.begin(), ports.end());
        return ports;
    }


    void robot::clear_topology_unlocked()
    {
        // 删除串口对象或电机之前，停止并等待接收线程结束。接收线程处理一帧时可能持有局部电机指针。
        for (lively_serial *transport : ser)
        {
            if (transport != nullptr)
            {
                transport->set_run_flag(false);
            }
        }
        for (std::thread& receiver : ser_recv_threads)
        {
            if (receiver.joinable())
            {
                receiver.join();
            }
        }
        ser_recv_threads.clear();

        // 释放传输对象前先清空接收映射。先释放通信板、端口和电机，再删除它们引用的串口父对象；即使接收线程已结束，也不应让析构函数保留悬空传输指针。
        for (lively_serial *transport : ser)
        {
            if (transport != nullptr)
            {
                transport->init_map_motor(nullptr);
            }
        }

        // canboard 拥有 canport，canport 拥有 motor。索引向量不持有所有权，必须配合对象销毁进行清理。
        CANPorts.clear();
        Motors.clear();
        CANboards.clear();

        for (lively_serial *transport : ser)
        {
            if (transport != nullptr)
            {
                transport->close();
                delete transport;
            }
        }
        ser.clear();
        str.clear();
        topology_ready_.store(false);
    }

    bool robot::init_ser_unlocked()
    {
        str.clear();
        std::size_t expected_port_count = 0U;
        std::vector<int> serial_ids;
        for (int board_id = 1; board_id <= CANboard_num; ++board_id)
        {
            int port_count = 0;
            const std::string board_prefix =
                "robot/CANboard/No_" + std::to_string(board_id) +
                "_CANboard/";
            if (!quadruped_common::get_param(n, board_prefix + "CANport_num", port_count) ||
                port_count <= 0)
            {
                topology_error_ = "missing or invalid CANport_num for board " +
                                   std::to_string(board_id);
                return false;
            }
            expected_port_count += static_cast<std::size_t>(port_count);

            for (int port_id = 1; port_id <= port_count; ++port_id)
            {
                int serial_id = 0;
                const std::string port_prefix = board_prefix + "CANport/CANport_" +
                                                std::to_string(port_id) + "/";
                if (!quadruped_common::get_param(n, port_prefix + "serial_id", serial_id) ||
                    serial_id < 1)
                {
                    topology_error_ = "invalid serial_id for board " +
                                       std::to_string(board_id) + " port " +
                                       std::to_string(port_id);
                    return false;
                }
                if (std::find(serial_ids.begin(), serial_ids.end(), serial_id) !=
                    serial_ids.end())
                {
                    topology_error_ = "duplicate serial_id " + std::to_string(serial_id);
                    return false;
                }
                serial_ids.push_back(serial_id);
            }
        }

        if (!Serial_Type.empty())
        {
            const std::vector<std::string> discovered =
                list_serial_ports(Serial_Type);
            std::vector<std::string> supported_ports;
            supported_ports.reserve(discovered.size());
            for (const std::string& port : discovered)
            {
                if (serial_pid_vid(port.c_str()) > 0)
                {
                    supported_ports.push_back(port);
                }
            }
            if (supported_ports.size() != expected_port_count)
            {
                topology_error_ = "Serial_Type " + Serial_Type + " discovered " +
                                  std::to_string(supported_ports.size()) +
                                  " supported controllers; expected " +
                                  std::to_string(expected_port_count);
                return false;
            }

            for (const int serial_id : serial_ids)
            {
                if (serial_id < 1 ||
                    static_cast<std::size_t>(serial_id) > supported_ports.size())
                {
                    topology_error_ = "topology references an unknown serial_id " +
                                      std::to_string(serial_id);
                    return false;
                }
                const std::string& port =
                    supported_ports[static_cast<std::size_t>(serial_id - 1)];
                RCLCPP_INFO(rclcpp::get_logger("livelybot_serial"), "Serial id %d discovered by %s: %s", serial_id,
                         Serial_Type.c_str(), port.c_str());
                str.push_back(port);
            }
        }

        if (Serial_Type.empty())
        {
            std::vector<int> binding_ids;
            std::vector<std::string> binding_roles, binding_ports;
            if (!quadruped_common::get_param(n, "robot.Serial_Ports.ids", binding_ids) ||
                !quadruped_common::get_param(n, "robot.Serial_Ports.roles", binding_roles) ||
                !quadruped_common::get_param(n, "robot.Serial_Ports.ports", binding_ports) ||
                binding_ids.size() != binding_roles.size() ||
                binding_ids.size() != binding_ports.size()) {
                topology_error_ = "robot.Serial_Ports requires matching ids, roles and ports arrays";
                return false;
            }
            std::vector<hardware::SerialPortBinding> configured_bindings;
            for (std::size_t index = 0; index < binding_ids.size(); ++index) {
                hardware::SerialPortBinding binding;
                binding.serial_id = binding_ids[index];
                binding.role = binding_roles[index];
                binding.path = binding_ports[index];
                configured_bindings.push_back(std::move(binding));
            }

            std::vector<hardware::SerialPortBinding> indexed_bindings;
            if (!hardware::normalizeSerialPortBindings(
                    configured_bindings, expected_port_count, indexed_bindings,
                    topology_error_))
            {
                return false;
            }

            for (const int serial_id : serial_ids)
            {
                if (serial_id < 1 ||
                    static_cast<std::size_t>(serial_id) > indexed_bindings.size())
                {
                    topology_error_ = "topology references an unknown serial_id " +
                                      std::to_string(serial_id);
                    return false;
                }
            }

            std::vector<std::string> resolved_targets(indexed_bindings.size());
            for (std::size_t index = 0U; index < indexed_bindings.size(); ++index)
            {
                char resolved_path[PATH_MAX] = {};
                if (::realpath(indexed_bindings[index].path.c_str(), resolved_path) == nullptr)
                {
                    topology_error_ = "stable serial path for role " +
                                      indexed_bindings[index].role +
                                      " does not resolve: " + indexed_bindings[index].path;
                    return false;
                }

                struct stat status = {};
                if (::stat(resolved_path, &status) != 0 || !S_ISCHR(status.st_mode))
                {
                    topology_error_ = "stable serial path for role " +
                                      indexed_bindings[index].role +
                                      " does not resolve to a character device";
                    return false;
                }
                resolved_targets[index] = resolved_path;
            }
            if (!hardware::validateResolvedSerialTargets(
                    indexed_bindings, resolved_targets, topology_error_))
            {
                return false;
            }

            // 通过拓扑中显式的 serial_id 引用建立传输顺序。不使用 YAML 排列顺序或 /dev 枚举顺序关联腿与控制器。
            for (const int serial_id : serial_ids)
            {
                const std::size_t binding_index = static_cast<std::size_t>(serial_id - 1);
                const hardware::SerialPortBinding& binding = indexed_bindings[binding_index];
                const std::string& target = resolved_targets[binding_index];
                if (serial_pid_vid(target.c_str()) <= 0)
                {
                    topology_error_ = "serial device for role " + binding.role +
                                      " is not a supported RI controller: " + target;
                    return false;
                }
                RCLCPP_INFO(rclcpp::get_logger("livelybot_serial"), "Serial id %d role %s: %s -> %s", serial_id,
                         binding.role.c_str(), binding.path.c_str(), target.c_str());
                str.push_back(target);
            }
        }

        try
        {
            for (std::string& port : str)
            {
                std::unique_ptr<lively_serial> transport(
                    new lively_serial(&port, static_cast<uint32_t>(Seial_baudrate)));
                if (!transport->is_ready())
                {
                    topology_error_ = "serial port failed to open: " + port;
                    return false;
                }
                // 先插入仍由智能指针持有的裸指针。若向量扩容抛出异常，unique_ptr 会关闭传输；索引插入成功后才转移所有权。
                ser.push_back(transport.get());
                transport.release();
            }
        }
        catch (const std::exception& exception)
        {
            topology_error_ = std::string("serial allocation/open failed: ") +
                               exception.what();
            return false;
        }

        return true;
    }

    bool robot::build_boards_unlocked()
    {
        CANboards.clear();
        CANPorts.clear();
        Motors.clear();

        std::size_t serial_offset = 0U;
        try
        {
            CANboards.reserve(static_cast<std::size_t>(CANboard_num));
            // 配置的串口数量也是 CAN 端口数量上限。构造通信板前，先为非拥有型索引向量预留容量，避免后续分配失败中断所有权转移。
            CANPorts.reserve(ser.size());
            for (int board_id = 1; board_id <= CANboard_num; ++board_id)
            {
                CANboards.emplace_back(n, board_id, &ser, serial_offset);
                canboard& board = CANboards.back();
                if (!board.is_valid())
                {
                    topology_error_ = "CANboard " + std::to_string(board_id) +
                                       " failed: " + board.error_message();
                    return false;
                }
                board.push_CANport(&CANPorts);
                serial_offset += static_cast<std::size_t>(board.get_CANport_num());
            }
            if (serial_offset != ser.size())
            {
                topology_error_ = "configured CAN ports and serial transports differ";
                return false;
            }
            for (canport *port : CANPorts)
            {
                if (port == nullptr || !port->is_valid())
                {
                    topology_error_ = "invalid CAN port in topology";
                    return false;
                }
                port->puch_motor(&Motors);
            }
        }
        catch (const std::exception& exception)
        {
            topology_error_ = std::string("CAN topology allocation failed: ") +
                               exception.what();
            return false;
        }
        return !CANboards.empty() && !CANPorts.empty() && !Motors.empty();
    }

    bool robot::start_receivers_unlocked()
    {
        try
        {
            // 创建线程前预留容量，避免向量重新分配失败时析构仍可 join 的临时线程，进而触发 std::terminate()。
            ser_recv_threads.reserve(ser.size());
            for (lively_serial *transport : ser)
            {
                if (transport == nullptr || !transport->is_ready())
                {
                    topology_error_ = "cannot start receiver for unavailable serial port";
                    return false;
                }
                ser_recv_threads.emplace_back(&lively_serial::recv_1for6_42, transport);
            }
        }
        catch (const std::exception& exception)
        {
            topology_error_ = std::string("receiver thread creation failed: ") +
                               exception.what();
            return false;
        }
        return ser_recv_threads.size() == ser.size();
    }

    bool robot::rebuild_topology_unlocked()
    {
        ++topology_generation_;
        clear_topology_unlocked();
        if (!init_ser_unlocked() || !build_boards_unlocked() ||
            !start_receivers_unlocked())
        {
            clear_topology_unlocked();
            fault_latched_.store(true);
            topology_ready_.store(false);
            return false;
        }

        // 只对已完整构造且尚未公开的拓扑执行协议操作。本方法返回前，公共接口均无法看到该拓扑。
        slave_v = 3.0f;
        for (canboard& board : CANboards)
        {
            slave_v = board.set_port_motor_num();
        }
        if (slave_v >= 4.1f)
        {
            for (canboard& board : CANboards)
            {
                board.canboard_fdcan_reset();
            }
        }
        fun_v = (slave_v < 4.0f) ? fun_v1 : fun_v2;
        if (motor_timeout_ms != 0)
        {
            for (canboard& board : CANboards)
            {
                board.set_time_out(static_cast<int16_t>(motor_timeout_ms));
            }
        }
        for (canboard& board : CANboards)
        {
            if (fun_v >= fun_v4)
            {
                board.send_get_motor_state_cmd2();
            }
            else
            {
                board.send_get_motor_state_cmd();
            }
        }

        if (topology_has_error_unlocked())
        {
            topology_error_ = "serial transport failed during topology setup";
            clear_topology_unlocked();
            fault_latched_.store(true);
            topology_ready_.store(false);
            return false;
        }

        topology_ready_.store(true);
        fault_latched_.store(false);
        topology_error_.clear();
        return true;
    }

    bool robot::rebuild_topology()
    {
        // 等待事务锁前先关闭门控。重连待处理时，新控制或快照调用必须立即拒绝，不能排队等待部分释放的拓扑。
        topology_ready_.store(false);
        fault_latched_.store(true);
        std::lock_guard<std::mutex> tx_lock(tx_mutex_);
        std::unique_lock<std::shared_mutex> topology_lock(topology_mutex_);
        try
        {
            return rebuild_topology_unlocked();
        }
        catch (const std::exception& exception)
        {
            try
            {
                topology_error_ = std::string("topology rebuild exception: ") +
                                   exception.what();
            }
            catch (...)
            {
                topology_error_ = "topology rebuild exception";
            }
        }
        catch (...)
        {
            topology_error_ = "topology rebuild failed with an unknown exception";
        }

        // 重连线程不能因意外的分配或传输初始化异常而终止进程。仍持有拓扑独占锁时，清理所有部分构造的对象。
        clear_topology_unlocked();
        fault_latched_.store(true);
        topology_ready_.store(false);
        return false;
    }

    bool robot::init_ser()
    {
        return rebuild_topology();
    }

    bool robot::topology_has_error_unlocked() const
    {
        for (const lively_serial* transport : ser)
        {
            if (transport == nullptr || transport->is_serial_error() ||
                !transport->is_ready())
            {
                return true;
            }
        }
        return false;
    }

    void robot::check_error(void)
    {
        while (error_check_running_.load() && rclcpp::ok())
        {
            bool transport_error = false;
            {
                std::shared_lock<std::shared_mutex> topology_lock(topology_mutex_);
                transport_error = !topology_ready_.load() || topology_has_error_unlocked();
            }

            if (transport_error)
            {
                fault_latched_.store(true);
                // 尽力停止：设备仍有响应时，释放端口前先发送现有 MODE_STOP。操作有时间界限；此处有意忽略布尔返回值，因为重连会重试整个流程。
                stop_and_flush(3U);
                if (error_check_running_.load() && rclcpp::ok() && rebuild_topology())
                {
                    RCLCPP_INFO(rclcpp::get_logger("livelybot_serial"), "Serial topology reconnected");
                }
                else if (error_check_running_.load() && rclcpp::ok())
                {
                    const std::string error = last_error();
                    RCLCPP_ERROR_THROTTLE(rclcpp::get_logger("livelybot_serial"), quadruped_common::steady_clock(), 2000, "Serial topology reconnect failed: %s",
                                       error.c_str());
                }
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
        }
    }

    /**
     * @brief 设置每个通道的电机数量，并查询主控板固件版本
     */
    void robot::set_port_motor_num()
    {
        std::unique_lock<std::mutex> tx_lock(tx_mutex_, std::try_to_lock);
        if (!tx_lock.owns_lock())
        {
            return;
        }
        std::unique_lock<std::shared_mutex> topology_lock(topology_mutex_,
                                                            std::try_to_lock);
        if (!topology_lock.owns_lock())
        {
            return;
        }
        if (!topology_ready_.load() || fault_latched_.load())
        {
            return;
        }
        for (canboard &cb : CANboards)
        {
            slave_v = cb.set_port_motor_num();
        }
    }


    motor_query_result robot::send_get_motor_state_cmd()
    {
        std::unique_lock<std::mutex> tx_lock(tx_mutex_, std::try_to_lock);
        if (!tx_lock.owns_lock())
        {
            return motor_query_result::busy;
        }
        std::shared_lock<std::shared_mutex> topology_lock(topology_mutex_,
                                                            std::try_to_lock);
        if (!topology_lock.owns_lock())
        {
            return motor_query_result::busy;
        }
        if (!topology_ready_.load() || fault_latched_.load())
        {
            return motor_query_result::unavailable;
        }
        bool all_ok = !CANboards.empty();
        if (fun_v >= fun_v4)
        {
            for (canboard &cb : CANboards)
            {
                if (!cb.send_get_motor_state_cmd2())
                {
                    all_ok = false;
                }
            }
        }
        else if (fun_v >= fun_v2 || control_type == 0)
        {
            for (canboard &cb : CANboards)
            {
                if (!cb.send_get_motor_state_cmd())
                {
                    all_ok = false;
                }
            }
        }
        else
        {
            // 位置 PD 运行时，反馈查询绝不能回退为零速度控制命令。
            return motor_query_result::unsupported;
        }
        return all_ok ? motor_query_result::sent : motor_query_result::transport_error;
    }


    void robot::send_get_motor_version_cmd()
    {
        std::unique_lock<std::mutex> tx_lock(tx_mutex_, std::try_to_lock);
        if (!tx_lock.owns_lock())
        {
            return;
        }
        std::shared_lock<std::shared_mutex> topology_lock(topology_mutex_,
                                                            std::try_to_lock);
        if (!topology_lock.owns_lock())
        {
            return;
        }
        if (!topology_ready_.load() || fault_latched_.load())
        {
            return;
        }
        if (slave_v < 4.0f)
        {
            RCLCPP_ERROR(rclcpp::get_logger("livelybot_serial"), "The current communication board does not support this function!!!");
            return;
        }

        for (canboard &cb : CANboards)
        {
            cb.send_get_motor_version_cmd();
        }
    }


    void robot::motor_version_detection()
    {
        std::unique_lock<std::mutex> tx_lock(tx_mutex_, std::try_to_lock);
        if (!tx_lock.owns_lock())
        {
            return;
        }
        std::unique_lock<std::shared_mutex> topology_lock(topology_mutex_,
                                                            std::try_to_lock);
        if (!topology_lock.owns_lock())
        {
            return;
        }
        if (!topology_ready_.load() || fault_latched_.load())
        {
            return;
        }
        uint16_t v_old = 0xFFFF;
        uint16_t i = 0;

        RCLCPP_INFO(rclcpp::get_logger("livelybot_serial"), "---------------motor version---------------------");
        for (motor *m : Motors)
        {
            if (m == nullptr)
            {
                continue;
            }
            const auto v = m->get_version_snapshot();
            RCLCPP_INFO(rclcpp::get_logger("livelybot_serial"), "motors[%02d]: id:%02d v%d.%d.%d", i++, v.id, v.major, v.minor, v.patch);
            const uint16_t v_new = v.major << 12 | (v.minor << 4) | v.patch;
            if (v_old > v_new && v_new != 0)
            {
                v_old = v_new;
            }
        }
        RCLCPP_INFO(rclcpp::get_logger("livelybot_serial"), "-------------------------------------------------");

        if (v_old >= COMBINE_VERSION(4, 4, 6))
        {
            fun_v = fun_v5;
        }
        else if (v_old >= COMBINE_VERSION(4, 2, 3))
        {
            fun_v = fun_v4;
        }
        else if (v_old >= COMBINE_VERSION(4, 2, 2))
        {
            fun_v = fun_v3;
        }
        else if (v_old >= COMBINE_VERSION(4, 2, 0))
        {
            fun_v = fun_v2;
        }
        else
        {
            fun_v = fun_v1;
        }

        for (canboard &cb : CANboards)
        {
            cb.set_fun_v(fun_v);
        }

        RCLCPP_INFO(rclcpp::get_logger("livelybot_serial"), "fun_v = %d", fun_v);


        uint8_t v = 0;
        uint8_t v2 = 0;

        for (motor *m : Motors)
        {
            v = m->get_version_snapshot().major;

            if (v == 5 && v2 != 0 && v != v2)
            {
                RCLCPP_ERROR(rclcpp::get_logger("livelybot_serial"), "The motor version is notInconsistent motor version!!!");
                fault_latched_.store(true);
                topology_error_ = "inconsistent motor firmware versions";
                return;
            }

            v2 = v;

            if (v == 5)
            {
                m->set_type(mGeneral);
            }
        }
    }


    // 将所有数据置为 0xFF
    void robot::set_data_reset()
    {
        std::unique_lock<std::mutex> tx_lock(tx_mutex_, std::try_to_lock);
        if (!tx_lock.owns_lock())
        {
            return;
        }
        std::shared_lock<std::shared_mutex> topology_lock(topology_mutex_,
                                                            std::try_to_lock);
        if (!topology_lock.owns_lock())
        {
            return;
        }
        if (!topology_ready_.load() || fault_latched_.load())
        {
            return;
        }
        if (fun_v < fun_v3)
        {
            RCLCPP_ERROR(rclcpp::get_logger("livelybot_serial"), "The current feature version is not supported!!!");
            return;
        }

        for (canboard &cb : CANboards)
        {
            cb.set_data_reset();
        }
    }


    void robot::chevk_motor_connection_version()
    {
        int t = 0;
        int num = 0;
        std::vector<int> board;
        std::vector<int> port;
        std::vector<int> id;

        RCLCPP_INFO(rclcpp::get_logger("livelybot_serial"), "Detecting motor connection");
        while (t++ < 20)
        {
            send_get_motor_version_cmd();
            rclcpp::sleep_for(std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::duration<double>(0.1)));

            std::vector<motor_feedback_snapshot> snapshots;
            if (!get_motor_feedback_snapshots(snapshots))
            {
                return;
            }
            num = 0;
            std::vector<int>().swap(board);
            std::vector<int>().swap(port);
            std::vector<int>().swap(id);
            for (const motor_feedback_snapshot& snapshot : snapshots)
            {
                if (snapshot.version.major != 0)
                {
                    ++num;
                }
                else
                {
                    board.push_back(snapshot.canboard);
                    port.push_back(snapshot.canport);
                    id.push_back(snapshot.id);
                }
            }

            if (num == static_cast<int>(snapshots.size()))
            {
                break;
            }

            if (t % 100 == 0)
            {
                RCLCPP_INFO(rclcpp::get_logger("livelybot_serial"), ".");
            }
        }

        if (num == static_cast<int>(motor_count()))
        {
            RCLCPP_INFO(rclcpp::get_logger("livelybot_serial"), "\033[1;32mAll motor connections are normal\033[0m");
        }
        else
        {
            for (int i = 0; i < static_cast<int>(board.size()); i++)
            {
                RCLCPP_ERROR(rclcpp::get_logger("livelybot_serial"), "CANboard(%d) CANport(%d) id(%d) Motor connection disconnected!!!", board[i], port[i], id[i]);
            }
            rclcpp::sleep_for(std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::duration<double>(3)));
        }
        motor_version_detection();
    }


    void robot::chevk_motor_connection_position()
    {
        int t = 0;
        int num = 0;
        std::vector<int> board;
        std::vector<int> port;
        std::vector<int> id;

#define MAX_DELAY 2000 // 单位 ms

        RCLCPP_INFO(rclcpp::get_logger("livelybot_serial"), "Detecting motor connection");
        while (t++ < MAX_DELAY)
        {
            send_get_motor_state_cmd();
            rclcpp::sleep_for(std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::duration<double>(0.001)));

            std::vector<motor_feedback_snapshot> snapshots;
            if (!get_motor_feedback_snapshots(snapshots))
            {
                return;
            }
            num = 0;
            std::vector<int>().swap(board);
            std::vector<int>().swap(port);
            std::vector<int>().swap(id);
            for (const motor_feedback_snapshot& snapshot : snapshots)
            {
                if (snapshot.state.position != 999.0f)
                {
                    ++num;
                }
                else
                {
                    board.push_back(snapshot.canboard);
                    port.push_back(snapshot.canport);
                    id.push_back(snapshot.id);
                }
            }

            if (num == static_cast<int>(snapshots.size()))
            {
                break;
            }

            if (t % 1000 == 0)
            {
                RCLCPP_INFO(rclcpp::get_logger("livelybot_serial"), ".");
            }
        }

        if (num == static_cast<int>(motor_count()))
        {
            RCLCPP_INFO(rclcpp::get_logger("livelybot_serial"), "\033[1;32mAll motor connections are normal\033[0m");
        }
        else
        {
            for (int i = 0; i < static_cast<int>(board.size()); i++)
            {
                RCLCPP_ERROR(rclcpp::get_logger("livelybot_serial"), "CANboard(%d) CANport(%d) id(%d) Motor connection disconnected!!!", board[i], port[i], id[i]);
            }
            rclcpp::sleep_for(std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::duration<double>(5)));
        }
    }


    bool robot::set_stop()
    {
        return stop_and_flush();
    }


    bool robot::stop_and_flush(const unsigned int repetitions,
                               const std::chrono::milliseconds timeout)
    {
        constexpr unsigned int kMaximumRequestedStopFrames = 32U;
        if (repetitions == 0U || repetitions > kMaximumRequestedStopFrames)
        {
            RCLCPP_ERROR(rclcpp::get_logger("livelybot_serial"), "stop_and_flush repetitions must be in [1, %u]",
                      kMaximumRequestedStopFrames);
            return false;
        }

        if (timeout.count() <= 0)
        {
            RCLCPP_ERROR(rclcpp::get_logger("livelybot_serial"), "stop_and_flush timeout must be positive");
            return false;
        }

        const std::chrono::steady_clock::time_point deadline =
            std::chrono::steady_clock::now() + timeout;
        const unsigned int lock_attempts = static_cast<unsigned int>(
            std::min<std::int64_t>(1000, std::max<std::int64_t>(
                1, static_cast<std::int64_t>(timeout.count()) + 1)));

        std::unique_lock<std::mutex> tx_lock(tx_mutex_, std::defer_lock);
        if (!hardware::boundedRetryUntil(
                lock_attempts, deadline, std::chrono::milliseconds(1),
                [&tx_lock]() { return tx_lock.try_lock(); }))
        {
            RCLCPP_ERROR(rclcpp::get_logger("livelybot_serial"), "stop_and_flush timed out waiting for the transmit lock");
            return false;
        }

        std::shared_lock<std::shared_mutex> topology_lock(topology_mutex_,
                                                           std::defer_lock);
        if (!hardware::boundedRetryUntil(
                lock_attempts, deadline, std::chrono::milliseconds(1),
                [&topology_lock]() { return topology_lock.try_lock(); }))
        {
            RCLCPP_ERROR(rclcpp::get_logger("livelybot_serial"), "stop_and_flush timed out waiting for the topology lock");
            return false;
        }

        if (CANPorts.empty() || ser.empty() || CANPorts.size() != ser.size())
        {
            RCLCPP_ERROR(rclcpp::get_logger("livelybot_serial"), "stop_and_flush cannot run: CAN ports and serial transports are unavailable or mismatched");
            return false;
        }

        // 要求完成 repetitions 轮完整发送，并允许相同数量的瞬时失败重试轮次。实际时间截止点仍是锁竞争和重试调度的硬上限。
        const unsigned int max_attempts = repetitions * 2U;
        unsigned int successful_rounds = 0U;
        unsigned int attempts = 0U;
        while (attempts < max_attempts && successful_rounds < repetitions &&
               std::chrono::steady_clock::now() < deadline)
        {
            ++attempts;
            bool round_ok = true;
            for (std::size_t index = 0U; index < CANPorts.size(); ++index)
            {
                if (std::chrono::steady_clock::now() >= deadline)
                {
                    round_ok = false;
                    break;
                }
                canport* port = CANPorts[index];
                lively_serial* transport = ser[index];
                const auto remaining_before_send =
                    std::chrono::duration_cast<std::chrono::milliseconds>(
                        deadline - std::chrono::steady_clock::now());
                if (port == nullptr || transport == nullptr ||
                    remaining_before_send.count() <= 0 ||
                    !port->set_stop(remaining_before_send))
                {
                    round_ok = false;
                    continue;
                }

                const auto remaining =
                    std::chrono::duration_cast<std::chrono::milliseconds>(
                        deadline - std::chrono::steady_clock::now());
                // 接收线程在有界读取期间持有串口共享锁。判定停止事务失败前，允许等待一个完整读取超时周期。
                constexpr std::int64_t kStopDrainBudgetMs = 250;
                const auto drain_budget = std::chrono::milliseconds(
                    std::max<std::int64_t>(1, std::min<std::int64_t>(
                        kStopDrainBudgetMs,
                        static_cast<std::int64_t>(remaining.count()))));
                if (remaining.count() <= 0 ||
                    !transport->flush_output(drain_budget))
                {
                    round_ok = false;
                }
            }
            if (round_ok)
            {
                ++successful_rounds;
            }
            else if (attempts < max_attempts &&
                     std::chrono::steady_clock::now() < deadline)
            {
                RCLCPP_WARN(rclcpp::get_logger("livelybot_serial"), "stop_and_flush round %u failed; retrying within deadline",
                         attempts);
                std::this_thread::sleep_for(std::chrono::milliseconds(1));
            }
        }

        if (successful_rounds != repetitions)
        {
            RCLCPP_ERROR(rclcpp::get_logger("livelybot_serial"), "stop_and_flush failed after %u attempts (%u/%u complete transport rounds)",
                      attempts, successful_rounds, repetitions);
            return false;
        }

        static_assert(!protocol::kStopAcknowledgementSupported,
                      "Add ACK verification before changing stop confirmation semantics");
        RCLCPP_WARN_THROTTLE(rclcpp::get_logger("livelybot_serial"), quadruped_common::steady_clock(), 5000,
            "MODE_STOP writes drained, but this protocol has no STOP ACK; "
            "motor disable remains unconfirmed");
        return true;
    }


    void robot::set_reset()
    {
        std::unique_lock<std::mutex> tx_lock(tx_mutex_, std::try_to_lock);
        if (!tx_lock.owns_lock())
        {
            return;
        }
        std::shared_lock<std::shared_mutex> topology_lock(topology_mutex_,
                                                            std::try_to_lock);
        if (!topology_lock.owns_lock())
        {
            return;
        }
        if (!topology_ready_.load() || fault_latched_.load())
        {
            return;
        }
        for (canboard &cb : CANboards)
        {
            cb.set_reset();
        }

        rclcpp::sleep_for(std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::duration<double>(0.2)));
    }


    void robot::set_reset_zero()
    {
        std::unique_lock<std::mutex> tx_lock(tx_mutex_, std::try_to_lock);
        if (!tx_lock.owns_lock())
        {
            return;
        }
        std::shared_lock<std::shared_mutex> topology_lock(topology_mutex_,
                                                            std::try_to_lock);
        if (!topology_lock.owns_lock())
        {
            return;
        }
        if (!topology_ready_.load() || fault_latched_.load())
        {
            return;
        }
        for (canboard &cb : CANboards)
        {
            cb.set_reset_zero();
        }
    }


    void robot::set_reset_zero(std::initializer_list<int> motors)
    {
        std::unique_lock<std::mutex> tx_lock(tx_mutex_, std::try_to_lock);
        if (!tx_lock.owns_lock())
        {
            return;
        }
        std::shared_lock<std::shared_mutex> topology_lock(topology_mutex_,
                                                            std::try_to_lock);
        if (!topology_lock.owns_lock())
        {
            return;
        }
        if (!topology_ready_.load() || fault_latched_.load())
        {
            return;
        }
        for (auto const &motor : motors)
        {
            if (motor < 0 || static_cast<std::size_t>(motor) >= Motors.size() ||
                Motors[static_cast<std::size_t>(motor)] == nullptr)
            {
                RCLCPP_ERROR(rclcpp::get_logger("livelybot_serial"), "Motor index %d is outside the current topology", motor);
                continue;
            }
            int board_id = Motors[motor]->get_motor_belong_canboard() - 1;
            int port_id = Motors[motor]->get_motor_belong_canport() - 1;
            int motor_id = Motors[motor]->get_motor_id();
            RCLCPP_INFO(rclcpp::get_logger("livelybot_serial"), "%d, %d, %d\n", board_id, port_id, motor_id);

            if (port_id < 0 || static_cast<std::size_t>(port_id) >= CANPorts.size() ||
                CANPorts[static_cast<std::size_t>(port_id)] == nullptr)
            {
                RCLCPP_ERROR(rclcpp::get_logger("livelybot_serial"), "Motor %d has no valid CAN port", motor);
                continue;
            }
            CANPorts[static_cast<std::size_t>(port_id)]->set_reset(motor_id);
            rclcpp::sleep_for(std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::duration<double>(0.1)));

            RCLCPP_INFO(rclcpp::get_logger("livelybot_serial"), "Motor %d settings have been successfully restored. Initiating zero position reset.", motor);
            if (CANPorts[static_cast<std::size_t>(port_id)]->set_reset_zero(motor_id) == 0)
            {
                RCLCPP_INFO(rclcpp::get_logger("livelybot_serial"), "Motor %d reset to zero position successfully, awaiting settings save.null", motor);
                if (CANPorts[static_cast<std::size_t>(port_id)]->set_conf_write(motor_id) == 0)
                {
                    RCLCPP_INFO(rclcpp::get_logger("livelybot_serial"), "Motor %d settings saved successfully.", motor);
                }
                else
                {
                    RCLCPP_ERROR(rclcpp::get_logger("livelybot_serial"), "Motor %d settings saved failed.", motor);
                }
            }
            else
            {
                RCLCPP_ERROR(rclcpp::get_logger("livelybot_serial"), "Motor %d reset to zero position failed.", motor);
            }
        }
    }


    void robot::set_motor_runzero()
    {
        std::unique_lock<std::mutex> tx_lock(tx_mutex_, std::try_to_lock);
        if (!tx_lock.owns_lock())
        {
            return;
        }
        std::shared_lock<std::shared_mutex> topology_lock(topology_mutex_,
                                                            std::try_to_lock);
        if (!topology_lock.owns_lock())
        {
            return;
        }
        if (!topology_ready_.load() || fault_latched_.load())
        {
            return;
        }
        for (int i = 0; i < 5; i++)
        {
            for (canboard &cb : CANboards)
            {
                cb.set_motor_runzero();
            }
            rclcpp::sleep_for(std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::duration<double>(0.01)));
        }
        rclcpp::sleep_for(std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::duration<double>(1)));
    }


    void robot::set_timeout(int16_t t_ms)
    {
        std::unique_lock<std::mutex> tx_lock(tx_mutex_, std::try_to_lock);
        if (!tx_lock.owns_lock())
        {
            return;
        }
        std::shared_lock<std::shared_mutex> topology_lock(topology_mutex_,
                                                            std::try_to_lock);
        if (!topology_lock.owns_lock())
        {
            return;
        }
        if (!topology_ready_.load() || fault_latched_.load())
        {
            return;
        }
        for (int i = 0; i < 5; i++)
        {
            for (canboard &cb : CANboards)
            {
                cb.set_time_out(t_ms);
            }
            rclcpp::sleep_for(std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::duration<double>(0.01)));
        }
    }

    void robot::set_timeout(uint8_t portx, int16_t t_ms)
    {
        std::unique_lock<std::mutex> tx_lock(tx_mutex_, std::try_to_lock);
        if (!tx_lock.owns_lock())
        {
            return;
        }
        std::shared_lock<std::shared_mutex> topology_lock(topology_mutex_,
                                                            std::try_to_lock);
        if (!topology_lock.owns_lock())
        {
            return;
        }
        if (!topology_ready_.load() || fault_latched_.load() || CANboards.empty())
        {
            return;
        }
        if (portx >= CANboards.front().get_CANport_num())
        {
            RCLCPP_ERROR(rclcpp::get_logger("livelybot_serial"), "CAN port index %u is outside the current board", portx);
            return;
        }
        for (int i = 0; i < 5; i++)
        {
            CANboards[0].set_time_out(portx, t_ms);
            rclcpp::sleep_for(std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::duration<double>(0.01)));
        }
    }

    void robot::canboard_bootloader()
    {
        std::unique_lock<std::mutex> tx_lock(tx_mutex_, std::try_to_lock);
        if (!tx_lock.owns_lock())
        {
            return;
        }
        std::shared_lock<std::shared_mutex> topology_lock(topology_mutex_,
                                                            std::try_to_lock);
        if (!topology_lock.owns_lock())
        {
            return;
        }
        if (!topology_ready_.load() || fault_latched_.load())
        {
            return;
        }
        for (canboard &cb : CANboards)
        {
            cb.canboard_bootloader();
        }
    }

    void robot::canboard_fdcan_reset()
    {
        std::unique_lock<std::mutex> tx_lock(tx_mutex_, std::try_to_lock);
        if (!tx_lock.owns_lock())
        {
            return;
        }
        std::shared_lock<std::shared_mutex> topology_lock(topology_mutex_,
                                                            std::try_to_lock);
        if (!topology_lock.owns_lock())
        {
            return;
        }
        if (!topology_ready_.load() || fault_latched_.load())
        {
            return;
        }
        RCLCPP_INFO(rclcpp::get_logger("livelybot_serial"), "canboard fdcan reset");
        for (canboard &cb : CANboards)
        {
            cb.canboard_fdcan_reset();
        }
        rclcpp::sleep_for(std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::duration<double>(0.01)));
    }
}

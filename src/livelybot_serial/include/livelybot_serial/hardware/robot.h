#ifndef _ROBOT_H_
#define _ROBOT_H_

/*
 * livelybot_serial::robot
 * 机器人核心控制类，负责串口设备管理、CAN 控制板连接、电机命令发送、
 * IMU 数据接收以及关节状态发布。
 */

#include <iostream>
#include "livelybot_serial/hardware/canboard.h"
#include <quadruped_common/parameters.h>
#include <atomic>
#include <chrono>
#include <cstdint>
#include <exception>
#include <memory>
#include <shared_mutex>
#include <string>
#include <vector>
#include <thread>
#include <mutex>
#include <initializer_list>
#include <fstream>

#include <libserialport.h>
#include <algorithm>

#include <sensor_msgs/msg/joint_state.hpp>

#include "sensor_msgs/msg/imu.hpp"
#include <cmath>



namespace livelybot_serial
{
    enum class motor_query_result
    {
        sent,
        busy,
        unavailable,
        unsupported,
        transport_error,
    };

    struct motor_pd_command
    {
        float position = 0.0F;
        float velocity = 0.0F;
        float torque = 0.0F;
        float kp = 0.0F;
        float kd = 0.0F;
    };

    // 稳定的纯值反馈记录，不持有电机或当前拓扑的指针，因此重连线程替换拓扑时调用者仍可保留记录。
    struct motor_feedback_snapshot
    {
        std::size_t index = 0U;
        int id = 0;
        int canboard = 0;
        int canport = 0;
        std::string name;
        motor_back_t state{};
        std::uint64_t receive_sequence = 0U;
        double received_monotonic_seconds = 0.0;
        cdc_rx_motor_version_s version{};
        int position_limit = 0;
        int torque_limit = 0;
    };

    class robot
    {
    private:
        // 机器人名称与串口类型。Serial_Type 沿用参考项目的 /dev/ttyACM 前缀发现方式；空值保留安全工具使用的显式稳定绑定备用路径。
        std::string robot_name;
        std::string Serial_Type;

        // CAN 控制板数量与串口波特率
        int CANboard_num = 0, Seial_baudrate = 0;

        // ROS 节点句柄和发布器
        rclcpp::Node::SharedPtr n;
        bool stop_on_shutdown_;
        std::vector<canboard> CANboards;
        // CANboards/canport 的非拥有型索引。所有权归拓扑持有，且仅在接收线程结束后释放。
        std::vector<lively_serial *> ser;
        std::vector<motor *> Motors;
        std::vector<canport *> CANPorts;
        std::vector<std::thread> ser_recv_threads;
        std::vector<std::string> str;
        std::string SDK_version2 = "4.4.6"; // SDK版本
        std::atomic<bool> publish_joint_state{false};
        rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr joint_state_pub_;
        std::thread pub_thread_;
        std::thread error_check_thread_;
        std::atomic<bool> error_check_running_{true};
        mutable std::shared_mutex topology_mutex_;
        std::atomic<bool> topology_ready_{false};
        std::atomic<bool> fault_latched_{false};
        std::atomic<std::uint64_t> topology_generation_{0U};
        std::string topology_error_;
        fun_version fun_v = fun_v1;
        float slave_v = 3.0f;
        int control_type = 0;

        /* IMU 相关状态 */
        bool imu_limt_flag = false;  // 是否启用 IMU 角度限制
        bool imu_dir = false;       // IMU 安装方向
        float imu_limt_num = 0.0f, roll = 0.0f, pitch = 0.0f; // IMU 限制值和姿态角
        rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub;

        int motor_timeout_ms = 0;   // 电机通信超时时间。
// 正常多端口控制发送与紧急停止串行执行。各端口命令锁保护自己的 CDC 缓冲区；此锁防止多端口发送和停止事务与拓扑变化发生竞争。
        std::mutex tx_mutex_;
        mutable std::mutex imu_mutex_;

        bool rebuild_topology();
        bool rebuild_topology_unlocked();
        bool init_ser_unlocked();
        std::vector<std::string> list_serial_ports(
            const std::string& full_prefix) const;
        void clear_topology_unlocked();
        bool start_receivers_unlocked();
        bool build_boards_unlocked();
        bool topology_has_error_unlocked() const;
        // 调用者按顺序持有 tx_mutex_ 和 topology_mutex_ 共享锁。
        bool motor_send_2_unlocked();

    public:
        // 错误标志保持原子类型，以供诊断使用。
        std::atomic<int> motor_position_limit_flag{0};
        std::atomic<int> motor_torque_limit_flag{0};

        explicit robot(const rclcpp::Node::SharedPtr& node, bool stop_on_shutdown = true);
        ~robot();

        void publishJointStates();
        void detect_motor_limit();
        bool motor_send_2();
        bool is_initialized() const;
        std::string last_error() const;
        bool topology_ready() const;
        std::uint64_t topology_generation() const;
        std::size_t motor_count() const;
        bool get_motor_feedback_snapshot(std::size_t index,
                                         motor_feedback_snapshot& snapshot) const;
        bool get_motor_feedback_snapshots(
            std::vector<motor_feedback_snapshot>& snapshots) const;
        // 按索引顺序将所有配置电机作为一次事务提交。预期拓扑代数用于拒绝基于旧拓扑生成的命令。
        bool send_motor_pd_commands(const motor_pd_command* commands,
                                    std::size_t count,
                                    std::uint64_t expected_topology_generation);
        int serial_pid_vid(const char *name, int *pid, int *vid);
        int serial_pid_vid(const char *name);
        bool init_ser();
        void check_error();
        void set_port_motor_num();
        motor_query_result send_get_motor_state_cmd();
        void send_get_motor_version_cmd();
        void chevk_motor_connection_position();
        void chevk_motor_connection_version();
        bool set_stop();
        // 每个 CAN 端口发送一次现有 MODE_STOP 广播，并在超时范围内重试锁竞争和传输失败。返回成功表示停止帧已写出且主机输出队列已排空；协议没有 MODE_STOP 确认，因此不代表电机已实际失能。
        bool stop_and_flush(
            unsigned int repetitions = 3U,
            std::chrono::milliseconds timeout = std::chrono::milliseconds(2000));
        void set_reset();
        void set_reset_zero();
        void set_reset_zero(std::initializer_list<int> motors);
        void set_motor_runzero();
        void set_timeout(int16_t t_ms);
        void set_timeout(uint8_t portx, int16_t t_ms);
        void motor_version_detection();
        void set_data_reset();
        void canboard_bootloader();
        void canboard_fdcan_reset();
        bool imu_limt();
        void imuCallback(const sensor_msgs::msg::Imu::ConstSharedPtr& msg);
    };
}
#endif

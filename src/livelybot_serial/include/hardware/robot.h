#ifndef _ROBOT_H_
#define _ROBOT_H_

/*
 * livelybot_serial::robot
 * 机器人核心控制类，负责串口设备管理、CAN 控制板连接、电机命令发送、
 * IMU 数据接收以及关节状态发布。
 */

#include <iostream>
#include "canboard.h"
#include "ros/ros.h"
#include <thread>
#include <initializer_list>
#include <fstream>

#include <libserialport.h>
#include <dirent.h>
#include <algorithm>

#include <dynamic_reconfigure/server.h>
#include <livelybot_serial/robot_dynamic_config_20Config.h>
#include <sensor_msgs/JointState.h>

#include "sensor_msgs/Imu.h"
#include <cmath>
#include <boost/bind.hpp>


namespace livelybot_serial
{
    class robot
    {
    private:
        // 机器人名称与串口类型
        std::string robot_name, Serial_Type;

        // CAN 控制板数量与串口波特率
        int CANboard_num, Seial_baudrate;

        // ROS 节点句柄和发布器
        ros::NodeHandle n;
        std::vector<canboard> CANboards;
        std::vector<std::string> str;
        std::string SDK_version2 = "4.4.6"; // SDK版本
        std::atomic<bool> publish_joint_state;
        ros::Publisher joint_state_pub_;
        std::thread pub_thread_;
        std::thread error_check_thread_;
        fun_version fun_v = fun_v1;
        float slave_v = 3.0f;
        int control_type;

        /* IMU 相关状态 */
        bool imu_limt_flag = false;  // 是否启用 IMU 角度限制
        bool imu_dir = false;       // IMU 安装方向
        float imu_limt_num, roll, pitch; // IMU 限制值和姿态角
        ros::Subscriber imu_sub;

        int motor_timeout_ms = 0;   // 电机通信超时时间

    public:
        // 串口与电机对象容器
        std::vector<lively_serial *> ser;
        std::vector<motor *> Motors;
        std::vector<canport *> CANPorts;
        std::vector<std::thread> ser_recv_threads;
        int motor_position_limit_flag = 0;
        int motor_torque_limit_flag = 0;

        robot();
        ~robot();

        void publishJointStates();
        void detect_motor_limit();
        void motor_send_2();
        int serial_pid_vid(const char *name, int *pid, int *vid);
        int serial_pid_vid(const char *name);
        std::vector<std::string> list_serial_ports(const std::string& full_prefix);
        void init_ser();
        void check_error();
        int check_serial_dev_exist(int);
        void set_port_motor_num();
        void send_get_motor_state_cmd();
        void send_get_motor_version_cmd();
        void chevk_motor_connection_position();
        void chevk_motor_connection_version();
        void set_stop();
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
        void imuCallback(const sensor_msgs::Imu::ConstPtr& msg);
    };
}
#endif

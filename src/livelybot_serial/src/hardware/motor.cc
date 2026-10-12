/**
 * @file motor.cc
 * @brief 电机控制类实现
 * @details 实现了电机的初始化、控制、状态管理和数据转换等功能
 *
 * 主要功能包括：
 * 1. 电机初始化：从参数服务器获取电机配置信息（名称、ID、类型、位置限制、扭矩限制等）
 * 2. 数据转换：提供位置、速度、扭矩等数据类型之间的转换函数
 * 3. 电机控制：支持多种控制模式（位置、速度、扭矩、电压、电流等）
 * 4. 状态管理：处理和发布电机状态数据
 * 5. 安全限制：实现位置和扭矩的限制检查
 * 6. 版本管理：处理电机版本信息
 *
 * 类结构：
 * - motor：电机控制类，包含电机的所有操作和状态管理
 *
 * 主要方法：
 * - 构造函数：初始化电机参数和ROS发布者
 * - 数据转换方法：pos_float2int、vel_float2int、tqe_float2int等
 * - 控制方法：position、velocity、torque、voltage、current等
 * - 状态管理：fresh_data、send_state_cmd等
 * - 获取方法：get_motor_id、get_motor_type、get_feedback_snapshot等
 *
 * @author -
 * @version 1.0
 * @date -
 */
#include "livelybot_serial/hardware/motor.h"

#include <limits>
#include <chrono>

namespace
{

// 少数旧调用方会直接构造 motor，因此命令锁仍为可选参数，以保持源码兼容。由 canport 创建的电机始终共享端口提供的非空互斥锁。
class OptionalMutexLock
{
public:
    explicit OptionalMutexLock(std::mutex *mutex) : mutex_(mutex)
    {
        if (mutex_ != nullptr)
        {
            mutex_->lock();
        }
    }

    ~OptionalMutexLock()
    {
        if (mutex_ != nullptr)
        {
            mutex_->unlock();
        }
    }

    OptionalMutexLock(const OptionalMutexLock&) = delete;
    OptionalMutexLock& operator=(const OptionalMutexLock&) = delete;

private:
    std::mutex *mutex_;
};

}  // 命名空间结束。



motor::motor(const rclcpp::Node::SharedPtr& node, int _motor_num, int _CANport_num, int _CANboard_num,
             cdc_tr_message_s *_p_cdc_tx_message, int _id_max,
             std::mutex *_p_command_mutex)
: n(node), CANport_num(_CANport_num), CANboard_num(_CANboard_num),
  p_cdc_tx_message(_p_cdc_tx_message), p_command_mutex(_p_command_mutex),
  id_max(_id_max)
{
    bool config_ok = true;
    if (quadruped_common::get_param(n, "robot/CANboard/No_" + std::to_string(_CANboard_num) + "_CANboard/CANport/CANport_" + std::to_string(_CANport_num) + "/motor/motor" + std::to_string(_motor_num) + "/name", motor_name))
    {
        // 保留的代码示例（当前未启用）：
        // RCLCPP_INFO(rclcpp::get_logger("livelybot_serial"), "Got params name: %s",motor_name);
    }
    else
    {
        RCLCPP_ERROR(rclcpp::get_logger("livelybot_serial"), "Faile to get params name");
        config_ok = false;
    }
    _motor_pub = n->create_publisher<livelybot_msg::msg::MotorState>("/livelybot_real_real/" + motor_name + "_controller/state", 1);

    if (quadruped_common::get_param(n, "robot/CANboard/No_" + std::to_string(_CANboard_num) + "_CANboard/CANport/CANport_" + std::to_string(_CANport_num) + "/motor/motor" + std::to_string(_motor_num) + "/id", id))
    {
        // 保留的代码示例（当前未启用）：
        // RCLCPP_INFO(rclcpp::get_logger("livelybot_serial"), "Got params id: %d",id);
    }
    else
    {
        RCLCPP_ERROR(rclcpp::get_logger("livelybot_serial"), "Faile to get params id");
        config_ok = false;
    }

    std::string type_str;
    if (quadruped_common::get_param(n, "robot/CANboard/No_" + std::to_string(_CANboard_num) + "_CANboard/CANport/CANport_" + std::to_string(_CANport_num) + "/motor/motor" + std::to_string(_motor_num) + "/type", type_str))
    {
        try
        {
            RCLCPP_INFO(rclcpp::get_logger("livelybot_serial"), "Got params type: %s", type_str.c_str());
            type = motor_type2.at(type_str);
        }
    catch (const std::out_of_range& e)
    {
        RCLCPP_ERROR(rclcpp::get_logger("livelybot_serial"), "Motor model error: %s", type_str.c_str());
            // 保持电机处于无效或空类型。所属 robot 会拒绝无效拓扑，避免库构造函数直接终止整个进程。
            type = motor_type::null;
            config_ok = false;
        }
    }
    else
    {
        RCLCPP_ERROR(rclcpp::get_logger("livelybot_serial"), "Faile to get params type");
        config_ok = false;
    }
    if (quadruped_common::get_param(n, "robot/CANboard/No_" + std::to_string(_CANboard_num) + "_CANboard/CANport/CANport_" + std::to_string(_CANport_num) + "/motor/motor" + std::to_string(_motor_num) + "/num", num))
    {
        // 保留的代码示例（当前未启用）：
        // RCLCPP_INFO(rclcpp::get_logger("livelybot_serial"), "Got params num: %d",num);
    }
    else
    {
        RCLCPP_ERROR(rclcpp::get_logger("livelybot_serial"), "Faile to get params num");
        config_ok = false;
    }
    // 位置限位。
    if (quadruped_common::get_param(n, "robot/CANboard/No_" + std::to_string(_CANboard_num) + "_CANboard/CANport/CANport_" + std::to_string(_CANport_num) + "/motor/motor" + std::to_string(_motor_num) + "/pos_limit_enable", pos_limit_enable))
    {
        // 保留的代码示例（当前未启用）：
        // RCLCPP_INFO(rclcpp::get_logger("livelybot_serial"), "Got params pos_limit_enable: %s",pos_limit_enable?"true":"false");
    }
    else
    {
        RCLCPP_ERROR(rclcpp::get_logger("livelybot_serial"), "Faile to get params pos_upper");
        if (pos_limit_enable)
        {
            config_ok = false;
        }
    }
    if (quadruped_common::get_param(n, "robot/CANboard/No_" + std::to_string(_CANboard_num) + "_CANboard/CANport/CANport_" + std::to_string(_CANport_num) + "/motor/motor" + std::to_string(_motor_num) + "/pos_upper", pos_upper))
    {
        // 保留的代码示例（当前未启用）：
        // RCLCPP_INFO(rclcpp::get_logger("livelybot_serial"), "Got params pos_upper: %f",pos_upper);
    }
    else
    {
        RCLCPP_ERROR(rclcpp::get_logger("livelybot_serial"), "Faile to get params pos_upper");
    }
    if (quadruped_common::get_param(n, "robot/CANboard/No_" + std::to_string(_CANboard_num) + "_CANboard/CANport/CANport_" + std::to_string(_CANport_num) + "/motor/motor" + std::to_string(_motor_num) + "/pos_lower", pos_lower))
    {
        // 保留的代码示例（当前未启用）：
        // RCLCPP_INFO(rclcpp::get_logger("livelybot_serial"), "Got params pos_lower: %f",pos_lower);
    }
    else
    {
        RCLCPP_ERROR(rclcpp::get_logger("livelybot_serial"), "Faile to get params pos_lower");
        if (pos_limit_enable)
        {
            config_ok = false;
        }
    }
    // 力矩限位。
    if (quadruped_common::get_param(n, "robot/CANboard/No_" + std::to_string(_CANboard_num) + "_CANboard/CANport/CANport_" + std::to_string(_CANport_num) + "/motor/motor" + std::to_string(_motor_num) + "/tor_limit_enable", tor_limit_enable))
    {
        // 保留的代码示例（当前未启用）：
        // RCLCPP_INFO(rclcpp::get_logger("livelybot_serial"), "Got params tor_limit_enable: %s",tor_limit_enable?"true":"false");
    }
    else
    {
        RCLCPP_ERROR(rclcpp::get_logger("livelybot_serial"), "Faile to get params tor_upper");
        if (tor_limit_enable)
        {
            config_ok = false;
        }
    }
    if (quadruped_common::get_param(n, "robot/CANboard/No_" + std::to_string(_CANboard_num) + "_CANboard/CANport/CANport_" + std::to_string(_CANport_num) + "/motor/motor" + std::to_string(_motor_num) + "/tor_upper", tor_upper))
    {
        // 保留的代码示例（当前未启用）：
        // RCLCPP_INFO(rclcpp::get_logger("livelybot_serial"), "Got params tor_upper: %f",tor_upper);
    }
    else
    {
        RCLCPP_ERROR(rclcpp::get_logger("livelybot_serial"), "Faile to get params tor_upper");
    }
    if (quadruped_common::get_param(n, "robot/CANboard/No_" + std::to_string(_CANboard_num) + "_CANboard/CANport/CANport_" + std::to_string(_CANport_num) + "/motor/motor" + std::to_string(_motor_num) + "/tor_lower", tor_lower))
    {
        // 保留的代码示例（当前未启用）：
        // RCLCPP_INFO(rclcpp::get_logger("livelybot_serial"), "Got params tor_lower: %f",tor_lower);
    }
    else
    {
        RCLCPP_ERROR(rclcpp::get_logger("livelybot_serial"), "Faile to get params tor_lower");
        if (tor_limit_enable)
        {
            config_ok = false;
        }
    }
    if (quadruped_common::get_param(n, "robot/control_type", control_type))
    {
        // 保留的代码示例（当前未启用）：
        // RCLCPP_INFO(rclcpp::get_logger("livelybot_serial"), "Got params ontrol_type: %f",SDK_version);
    }
    else
    {
        RCLCPP_ERROR(rclcpp::get_logger("livelybot_serial"), "Faile to get params control_type");
        config_ok = false;
    }
    set_motor_type(type);
    data.time = 0;
    data.ID = id;
    data.mode = 0;
    data.fault = 0;
    data.position = 999.0f;
    data.velocity = 0;
    data.torque = 0;
    valid_.store(config_ok);
    if (!config_ok)
    {
        error_message_ = "one or more motor parameters are missing or invalid";
    }
}


inline int16_t motor::int16_limit(int32_t data)
{
    if (data >= 32700)
    {
        RCLCPP_INFO(rclcpp::get_logger("livelybot_serial"), "\033[1;32mPID output has reached the saturation limit.\033[0m");
        return (int16_t)32700;
    }
    else if (data <= -32700)
    {
        RCLCPP_INFO(rclcpp::get_logger("livelybot_serial"), "\033[1;32mPID output has reached the saturation limit.\033[0m");
        return (int16_t)-32700;
    }

    return (int16_t)data;
}


inline int16_t motor::pos_float2int(float in_data, uint8_t type)
{
    switch (type)
    {
    case (pos_vel_convert_type::radian_2pi):
        return int16_limit(in_data / my_2pi * 10000.0);
    case (pos_vel_convert_type::angle_360):
        return int16_limit(in_data / 360.0 * 10000.0);
    case (pos_vel_convert_type::turns):
        return int16_limit(in_data * 10000.0);
    default:
        return int16_t();
    }
}

inline int16_t motor::vel_float2int(float in_data, uint8_t type)
{
    switch (type)
    {
    case (pos_vel_convert_type::radian_2pi):
        return int16_limit(in_data / my_2pi * 4000.0);
    case (pos_vel_convert_type::angle_360):
        return int16_limit(in_data / 360.0 * 4000.0);
    case (pos_vel_convert_type::turns):
        return int16_limit(in_data * 4000.0);
    default:
        return int16_t();
    }
}

inline int16_t motor::tqe_float2int(float in_data, motor_type motor_type)
{
    auto it = motor_tqe_adj.find(motor_type);
    if (it == motor_tqe_adj.end())
    {
        RCLCPP_ERROR(rclcpp::get_logger("livelybot_serial"), "Motor Type SettingMotor type setting error");
        return 0;
    }

    return int16_limit(in_data / (it->second * 0.01f));
}


inline float motor::tqe_int2float(int16_t in_data, motor_type motor_type)
{
    auto it = motor_tqe_adj.find(motor_type);
    if (it == motor_tqe_adj.end())
    {
        RCLCPP_ERROR(rclcpp::get_logger("livelybot_serial"), "Motor Type SettingMotor type setting error");
        return 0.0f;
    }

    return (in_data * (it->second * 0.01f));
}


inline float motor::pid_scale(float in_data, motor_type motor_type)
{
    auto it = motor_tqe_adj.find(motor_type);
    if (it == motor_tqe_adj.end())
    {
        RCLCPP_ERROR(rclcpp::get_logger("livelybot_serial"), "Motor Type SettingMotor type setting error");
        return 0.0f;
    }

    return (in_data / it->second);
}


inline int16_t motor::kp_float2int(float in_data, uint8_t type, motor_type motor_type)
{
    in_data = pid_scale(in_data, motor_type);

    int32_t tqe = 0;
    switch (type)
    {
    case (pos_vel_convert_type::radian_2pi):
        tqe = (int32_t)(in_data * 10 * my_2pi);
        break;
    case (pos_vel_convert_type::angle_360):
        tqe = (int32_t)(in_data * 10 * 360);
        break;
    case (pos_vel_convert_type::turns):
        tqe = (int32_t)(in_data * 10);
        break;
    default:
        tqe = int16_t();
        break;
    }
    return int16_limit(tqe);
}


inline int16_t motor::ki_float2int(float in_data, uint8_t type, motor_type motor_type)
{
    in_data = pid_scale(in_data, motor_type);

    int32_t tqe = 0;
    switch (type)
    {
    case (pos_vel_convert_type::radian_2pi):
        tqe = (int32_t)(in_data * 10 * my_2pi);
        break;
    case (pos_vel_convert_type::angle_360):
        tqe = (int32_t)(in_data * 10 * 360);
        break;
    case (pos_vel_convert_type::turns):
        tqe = (int32_t)(in_data * 10);
        break;
    default:
        tqe = int16_t();
        break;
    }

    return int16_limit(tqe);
}

inline int16_t motor::kd_float2int(float in_data, uint8_t type, motor_type motor_type)
{
    in_data = pid_scale(in_data, motor_type);

    int32_t tqe = 0;
    switch (type)
    {
    case (pos_vel_convert_type::radian_2pi):
        tqe = (int32_t)(in_data * 10 * my_2pi);
        break;
    case (pos_vel_convert_type::angle_360):
        tqe = (int32_t)(in_data * 10 * 360);
        break;
    case (pos_vel_convert_type::turns):
        tqe = (int32_t)(in_data * 10);
        break;
    default:
        tqe = int16_t();
        break;
    }

    return int16_limit(tqe);
}

inline float motor::pos_int2float(int16_t in_data, uint8_t type)
{
    switch (type)
    {
    case (pos_vel_convert_type::radian_2pi):
        return (float)(in_data * my_2pi / 10000.0);
    case (pos_vel_convert_type::angle_360):
        return (float)(in_data * 360.0 / 10000.0);
    case (pos_vel_convert_type::turns):
        return (float)(in_data / 10000.0);
    default:
        return float();
    }
}

inline float motor::vel_int2float(int16_t in_data, uint8_t type)
{
    switch (type)
    {
    case (pos_vel_convert_type::radian_2pi):
        return (float)(in_data * my_2pi / 4000.0);
    case (pos_vel_convert_type::angle_360):
        return (float)(in_data * 360.0 / 4000.0);
    case (pos_vel_convert_type::turns):
        return (float)(in_data / 4000.0);
    default:
        return float();
    }
}


void motor::fresh_cmd_int16(float position, float velocity, float torque, float kp, float /* 积分增益 ki。 */, float kd, float acc, float voltage, float current)
{
    switch (control_type)
    {
    case (1):
        motor::position(position);
        break;
    case (2):
        motor::velocity(velocity);
        break;
    case (3):
        motor::torque(torque);
        break;
    case (4):
        motor::voltage(voltage);
        break;
    case (5):
        motor::current(current);
        break;
    case (6):
        motor::pos_vel_MAXtqe(position, velocity, torque);
        break;
    case (7):
        RCLCPP_ERROR(rclcpp::get_logger("livelybot_serial"), "This mode has beenThis mode is deprecated.");
        return;
    case (8):
        RCLCPP_ERROR(rclcpp::get_logger("livelybot_serial"), "This mode has beenThis mode is deprecated.");
        return;
    case (9):
        motor::pos_vel_tqe_kp_kd(position, velocity, torque, kp, kd);
        break;
    case (10):
        motor::pos_vel_kp_kd(position, velocity, kp, kd);
        break;
    case (11):
        motor::pos_vel_acc(position, velocity, acc);
        break;
    case (12):
        motor::pos_vel_tqe_kp_kd2(position, velocity, torque, kp, kd);
        break;
    default:
        RCLCPP_ERROR(rclcpp::get_logger("livelybot_serial"), "Incorrect setting of operation mode.");
        return;
    }
}

void motor::position(float position)
{
    OptionalMutexLock command_lock(p_command_mutex);
    if (p_cdc_tx_message->head.s.cmd != MODE_POSITION)
    {
        p_cdc_tx_message->head.s.head = 0xF7;
        p_cdc_tx_message->head.s.cmd = MODE_POSITION;
        p_cdc_tx_message->head.s.len = id_max * sizeof(int16_t);
        for (uint8_t i = 0; i < id_max; i++)
        {
            p_cdc_tx_message->data.position[i] = std::numeric_limits<int16_t>::min();
        }
    }

    p_cdc_tx_message->data.position[MEM_INDEX_ID(id)] = pos_float2int(position, pos_vel_type);
}

void motor::velocity(float velocity)
{
    OptionalMutexLock command_lock(p_command_mutex);
    if (p_cdc_tx_message->head.s.cmd != MODE_VELOCITY)
    {
        p_cdc_tx_message->head.s.head = 0xF7;
        p_cdc_tx_message->head.s.cmd = MODE_VELOCITY;
        p_cdc_tx_message->head.s.len = id_max * sizeof(int16_t);
        for (uint8_t i = 0; i < id_max; i++)
        {
            p_cdc_tx_message->data.position[i] = 0x0000;
        }
    }

    p_cdc_tx_message->data.velocity[MEM_INDEX_ID(id)] = vel_float2int(velocity, pos_vel_type);
}

void motor::torque(float torque)
{
    OptionalMutexLock command_lock(p_command_mutex);
    if (p_cdc_tx_message->head.s.cmd != MODE_TORQUE)
    {
        p_cdc_tx_message->head.s.head = 0xF7;
        p_cdc_tx_message->head.s.cmd = MODE_TORQUE;
        p_cdc_tx_message->head.s.len = id_max * sizeof(int16_t);
        for (uint8_t i = 0; i < id_max; i++)
        {
            p_cdc_tx_message->data.torque[i] = 0x0000;
        }
    }

    p_cdc_tx_message->data.torque[MEM_INDEX_ID(id)] =
        tqe_float2int(torque, type_.load());
}

void motor::voltage(float voltage)
{
    OptionalMutexLock command_lock(p_command_mutex);
    if (p_cdc_tx_message->head.s.cmd != MODE_VOLTAGE)
    {
        p_cdc_tx_message->head.s.head = 0xF7;
        p_cdc_tx_message->head.s.cmd = MODE_VOLTAGE;
        p_cdc_tx_message->head.s.len = id_max * sizeof(int16_t);
        for (uint8_t i = 0; i < id_max; i++)
        {
            p_cdc_tx_message->data.voltage[i] = 0x0000;
        }
    }

    p_cdc_tx_message->data.voltage[MEM_INDEX_ID(id)] = int16_limit(voltage * 10);
}

void motor::current(float current)
{
    OptionalMutexLock command_lock(p_command_mutex);
    if (p_cdc_tx_message->head.s.cmd != MODE_CURRENT)
    {
        p_cdc_tx_message->head.s.head = 0xF7;
        p_cdc_tx_message->head.s.cmd = MODE_CURRENT;
        p_cdc_tx_message->head.s.len = id_max * sizeof(int16_t);
        for (uint8_t i = 0; i < id_max; i++)
        {
            p_cdc_tx_message->data.current[i] = 0x0000;
        }
    }

    p_cdc_tx_message->data.current[MEM_INDEX_ID(id)] = int16_limit(current * 10);
}

void motor::set_motorout(int16_t t_ms)
{
    OptionalMutexLock command_lock(p_command_mutex);
    if (p_cdc_tx_message->head.s.cmd != MODE_TIME_OUT)
    {
        p_cdc_tx_message->head.s.head = 0xF7;
        p_cdc_tx_message->head.s.cmd = MODE_TIME_OUT;
        p_cdc_tx_message->head.s.len = id_max * sizeof(int16_t);
        for (uint8_t i = 0; i < id_max; i++)
        {
            p_cdc_tx_message->data.timeout[i] = 0x0000;
        }
    }

    p_cdc_tx_message->data.timeout[MEM_INDEX_ID(id)] = t_ms;
}

void motor::pos_vel_MAXtqe(float position, float velocity, float torque_max)
{
    OptionalMutexLock command_lock(p_command_mutex);
    if (p_cdc_tx_message->head.s.cmd != MODE_POS_VEL_TQE)
    {
        p_cdc_tx_message->head.s.head = 0xF7;
        p_cdc_tx_message->head.s.cmd = MODE_POS_VEL_TQE;
        p_cdc_tx_message->head.s.len = id_max * sizeof(motor_pos_val_tqe_s);
        for (uint8_t i = 0; i < id_max; i++)
        {
            p_cdc_tx_message->data.pos_val_tqe[i].pos = std::numeric_limits<int16_t>::min();
            p_cdc_tx_message->data.pos_val_tqe[i].val = 0x0000;
            p_cdc_tx_message->data.pos_val_tqe[i].tqe = 0x0000;
        }
    }
    p_cdc_tx_message->data.pos_val_tqe[MEM_INDEX_ID(id)].pos = pos_float2int(position, pos_vel_type);
    p_cdc_tx_message->data.pos_val_tqe[MEM_INDEX_ID(id)].val = vel_float2int(velocity, pos_vel_type);
    p_cdc_tx_message->data.pos_val_tqe[MEM_INDEX_ID(id)].tqe =
        tqe_float2int(torque_max, type_.load());
}

void motor::pos_vel_acc(float position, float velocity, float acc)
{
    OptionalMutexLock command_lock(p_command_mutex);
    if (p_cdc_tx_message->head.s.cmd != MODE_POS_VEL_ACC)
    {
        p_cdc_tx_message->head.s.head = 0xF7;
        p_cdc_tx_message->head.s.cmd = MODE_POS_VEL_ACC;
        p_cdc_tx_message->head.s.len = id_max * sizeof(motor_pos_val_tqe_rpd_s);
        for (uint8_t i = 0; i < id_max; i++)
        {
            p_cdc_tx_message->data.pos_val_acc[i].pos = std::numeric_limits<int16_t>::min();
            p_cdc_tx_message->data.pos_val_acc[i].val = 0x0000;
            p_cdc_tx_message->data.pos_val_acc[i].acc = 0x0000;
        }
    }
    p_cdc_tx_message->data.pos_val_acc[MEM_INDEX_ID(id)].pos = pos_float2int(position, pos_vel_type);
    p_cdc_tx_message->data.pos_val_acc[MEM_INDEX_ID(id)].val = vel_float2int(velocity, pos_vel_type);
    p_cdc_tx_message->data.pos_val_acc[MEM_INDEX_ID(id)].acc = int16_limit(acc * 1000);
}

void motor::pos_vel_tqe_kp_kd(float position, float velocity, float torque, float kp, float kd)
{
    OptionalMutexLock command_lock(p_command_mutex);
    if (p_cdc_tx_message->head.s.cmd != MODE_POS_VEL_TQE_KP_KD)
    {
        p_cdc_tx_message->head.s.head = 0xF7;
        p_cdc_tx_message->head.s.cmd = MODE_POS_VEL_TQE_KP_KD;
        p_cdc_tx_message->head.s.len = id_max * sizeof(motor_pos_val_tqe_rpd_s);
        for (uint8_t i = 0; i < id_max; i++)
        {
            p_cdc_tx_message->data.pos_val_tqe_rpd[i].pos = std::numeric_limits<int16_t>::min();
            p_cdc_tx_message->data.pos_val_tqe_rpd[i].val = 0x0000;
            p_cdc_tx_message->data.pos_val_tqe_rpd[i].tqe = 0x0000;
            p_cdc_tx_message->data.pos_val_tqe_rpd[i].rkp = 0x0000;
            p_cdc_tx_message->data.pos_val_tqe_rpd[i].rkd = 0x0000;
        }
    }
    p_cdc_tx_message->data.pos_val_tqe_rpd[MEM_INDEX_ID(id)].pos = pos_float2int(position, pos_vel_type);
    p_cdc_tx_message->data.pos_val_tqe_rpd[MEM_INDEX_ID(id)].val = vel_float2int(velocity, pos_vel_type);
    p_cdc_tx_message->data.pos_val_tqe_rpd[MEM_INDEX_ID(id)].tqe =
        tqe_float2int(torque, type_.load());
    p_cdc_tx_message->data.pos_val_tqe_rpd[MEM_INDEX_ID(id)].rkp =
        kp_float2int(kp, pos_vel_type, type_.load());
    p_cdc_tx_message->data.pos_val_tqe_rpd[MEM_INDEX_ID(id)].rkd =
        kd_float2int(kd, pos_vel_type, type_.load());
}

void motor::pos_vel_tqe_kp_kd2(float position, float velocity, float torque, float kp, float kd)
{
    OptionalMutexLock command_lock(p_command_mutex);
    if (p_cdc_tx_message->head.s.cmd != MODE_POS_VEL_TQE_KP_KD2)
    {
        p_cdc_tx_message->head.s.head = 0xF7;
        p_cdc_tx_message->head.s.cmd = MODE_POS_VEL_TQE_KP_KD2;
        p_cdc_tx_message->head.s.len = id_max * sizeof(motor_pos_val_tqe_rpd_s);
        for (uint8_t i = 0; i < id_max; i++)
        {
            p_cdc_tx_message->data.pos_val_tqe_rpd[i].pos = std::numeric_limits<int16_t>::min();
            p_cdc_tx_message->data.pos_val_tqe_rpd[i].val = 0x0000;
            p_cdc_tx_message->data.pos_val_tqe_rpd[i].tqe = 0x0000;
            p_cdc_tx_message->data.pos_val_tqe_rpd[i].rkp = 0x0000;
            p_cdc_tx_message->data.pos_val_tqe_rpd[i].rkd = 0x0000;
        }
    }
    p_cdc_tx_message->data.pos_val_tqe_rpd[MEM_INDEX_ID(id)].pos = pos_float2int(position, pos_vel_type);
    p_cdc_tx_message->data.pos_val_tqe_rpd[MEM_INDEX_ID(id)].val = vel_float2int(velocity, pos_vel_type);
    p_cdc_tx_message->data.pos_val_tqe_rpd[MEM_INDEX_ID(id)].tqe =
        tqe_float2int(torque, type_.load());
    p_cdc_tx_message->data.pos_val_tqe_rpd[MEM_INDEX_ID(id)].rkp =
        kp_float2int(kp, pos_vel_type, type_.load());
    p_cdc_tx_message->data.pos_val_tqe_rpd[MEM_INDEX_ID(id)].rkd =
        kd_float2int(kd, pos_vel_type, type_.load());
}

void motor::pos_vel_kp_kd(float position, float velocity, float kp, float kd)
{
    OptionalMutexLock command_lock(p_command_mutex);
    if (p_cdc_tx_message->head.s.cmd != MODE_POS_VEL_KP_KD)
    {
        p_cdc_tx_message->head.s.head = 0xF7;
        p_cdc_tx_message->head.s.cmd = MODE_POS_VEL_KP_KD;
        p_cdc_tx_message->head.s.len = id_max * sizeof(motor_pos_val_rpd_s);
        for (uint8_t i = 0; i < id_max; i++)
        {
            p_cdc_tx_message->data.pos_val_rpd[i].pos = std::numeric_limits<int16_t>::min();
            p_cdc_tx_message->data.pos_val_rpd[i].val = 0x0000;
            p_cdc_tx_message->data.pos_val_rpd[i].rkp = 0x0000;
            p_cdc_tx_message->data.pos_val_rpd[i].rkd = 0x0000;
        }
    }
    p_cdc_tx_message->data.pos_val_rpd[MEM_INDEX_ID(id)].pos = pos_float2int(position, pos_vel_type);
    p_cdc_tx_message->data.pos_val_rpd[MEM_INDEX_ID(id)].val = vel_float2int(velocity, pos_vel_type);
    p_cdc_tx_message->data.pos_val_rpd[MEM_INDEX_ID(id)].rkp =
        kp_float2int(kp, pos_vel_type, type_.load());
    p_cdc_tx_message->data.pos_val_rpd[MEM_INDEX_ID(id)].rkd =
        kd_float2int(kd, pos_vel_type, type_.load());
}


void motor::stop()
{
    OptionalMutexLock command_lock(p_command_mutex);
    if (p_cdc_tx_message->head.s.cmd != MODE_STOP)
    {
        p_cdc_tx_message->head.s.head = 0xF7;
        p_cdc_tx_message->head.s.cmd = MODE_STOP;
        p_cdc_tx_message->head.s.len = id_max * sizeof(uint8_t);
        for (uint8_t i = 0; i < id_max; i++)
        {
            p_cdc_tx_message->data.data[i] = 0;
        }
    }

    p_cdc_tx_message->data.data[MEM_INDEX_ID(id)] = 1;
}


void motor::brake()
{
    OptionalMutexLock command_lock(p_command_mutex);
    if (p_cdc_tx_message->head.s.cmd != MODE_BRAKE)
    {
        p_cdc_tx_message->head.s.head = 0xF7;
        p_cdc_tx_message->head.s.cmd = MODE_BRAKE;
        p_cdc_tx_message->head.s.len = id_max * sizeof(uint8_t);
        for (uint8_t i = 0; i < id_max; i++)
        {
            p_cdc_tx_message->data.data[i] = 0;
        }
    }

    p_cdc_tx_message->data.data[MEM_INDEX_ID(id)] = 1;
}


void motor::reset()
{
    OptionalMutexLock command_lock(p_command_mutex);
    if (p_cdc_tx_message->head.s.cmd != MODE_RESET)
    {
        p_cdc_tx_message->head.s.head = 0xF7;
        p_cdc_tx_message->head.s.cmd = MODE_RESET;
        p_cdc_tx_message->head.s.len = id_max * sizeof(uint8_t);
        for (uint8_t i = 0; i < id_max; i++)
        {
            p_cdc_tx_message->data.data[i] = 0;
        }
    }

    p_cdc_tx_message->data.data[MEM_INDEX_ID(id)] = 1;
}


/**
 * @brief 仅发送查询电机状态指令
 */
void motor::send_state_cmd()
{
    OptionalMutexLock command_lock(p_command_mutex);
    if (p_cdc_tx_message->head.s.cmd != MODE_MOTOR_STATE2)
    {
        p_cdc_tx_message->head.s.head = 0xF7;
        p_cdc_tx_message->head.s.cmd = MODE_MOTOR_STATE2;
        p_cdc_tx_message->head.s.len = id_max * sizeof(uint8_t);
        for (uint8_t i = 0; i < id_max; i++)
        {
            p_cdc_tx_message->data.data[i] = 0;
        }
    }

    p_cdc_tx_message->data.data[MEM_INDEX_ID(id)] = 1;
}


void motor::fresh_data(uint8_t mode, uint8_t fault, int16_t position, int16_t velocity, int16_t torque)
{
    motor_type type_snapshot = motor_type::null;
    pos_vel_convert_type pos_vel_snapshot = radian_2pi;
    {
        std::lock_guard<std::mutex> state_lock(state_mutex_);
        type_snapshot = type_.load();
        pos_vel_snapshot = pos_vel_type;
    }
    const float position_value = pos_int2float(position, pos_vel_snapshot);
    const float velocity_value = vel_int2float(velocity, pos_vel_snapshot);
    const float torque_value = tqe_int2float(torque, type_snapshot);
    const double timestamp = quadruped_common::system_now().seconds();
    livelybot_msg::msg::MotorState publish_message;

    {
        std::lock_guard<std::mutex> state_lock(state_mutex_);
        data.mode = mode;
        data.fault = fault;
        data.position = position_value;
        data.velocity = velocity_value;
        data.torque = torque_value;
        data.time = timestamp;
        received_monotonic_seconds_ = std::chrono::duration<double>(
            std::chrono::steady_clock::now().time_since_epoch()).count();
        ++receive_sequence_;
        p_msg.pos = position_value;
        p_msg.vel = velocity_value;
        p_msg.tau = torque_value;

        if(pos_limit_enable)
        {
            if(data.position > pos_upper)
            {
                RCLCPP_ERROR(rclcpp::get_logger("livelybot_serial"), "Motor %d exceed position upper limit.", id);
                pos_limit_flag.store(1);
            }
            else if(data.position < pos_lower)
            {
                RCLCPP_ERROR(rclcpp::get_logger("livelybot_serial"), "Motor %d exceed position lower limit.", id);
                pos_limit_flag.store(-1);
            }
        }

        if(tor_limit_enable)
        {
            if(data.torque > tor_upper)
            {
                RCLCPP_ERROR(rclcpp::get_logger("livelybot_serial"), "Motor %d exceed torque upper limit.", id);
                tor_limit_flag.store(1);
            }
            else if(data.torque < tor_lower)
            {
                RCLCPP_ERROR(rclcpp::get_logger("livelybot_serial"), "Motor %d exceed torque lower limit.", id);
                tor_limit_flag.store(-1);
            }
        }
        publish_message = p_msg;
    }

    // 持有状态互斥锁时不得调用 ROS。订阅者和诊断代码可能从其他线程同步查询快照。
    _motor_pub->publish(publish_message);
}


/** @brief 设置电机类型。
 * @param type 对应不同电机类型：0 为空类型，1 为 5046，2 为减速比 36 的 5047，3 为减速比 9 的 5047。 */
void motor::set_motor_type(size_t type)
{
    std::lock_guard<std::mutex> state_lock(state_mutex_);
    type_ = static_cast<motor_type>(type);
    // 保留的代码示例（当前未启用）：
    // std::cout << "type_:" << type_ << std::endl;
}


void motor::set_motor_type(motor_type type)
{
    std::lock_guard<std::mutex> state_lock(state_mutex_);
    type_ = type;
}


int motor::get_motor_id()
{
    return id;
}


int motor::get_motor_type()
{
    return type;
}


motor_type motor::get_motor_enum_type()
{
    return type_.load();
}


int motor::get_motor_num()
{
    return num;
}


int motor::get_motor_belong_canport()
{
    return CANport_num;
}


int motor::get_motor_belong_canboard()
{
    return CANboard_num;
}

motor_pos_val_tqe_rpd_s* motor::return_pos_val_tqe_rpd_p()
{
    return &cmd_int16_5param;
}

size_t motor::return_size_motor_pos_val_tqe_rpd_s()
{
    return sizeof(motor_pos_val_tqe_rpd_s);
}

bool motor::is_valid() const
{
    return valid_.load();
}

std::string motor::error_message() const
{
    return error_message_;
}

motor_back_t motor::get_feedback_snapshot(
    std::uint64_t* receive_sequence,
    double* received_monotonic_seconds) const
{
    std::lock_guard<std::mutex> state_lock(state_mutex_);
    if (receive_sequence != nullptr)
    {
        *receive_sequence = receive_sequence_;
    }
    if (received_monotonic_seconds != nullptr)
    {
        *received_monotonic_seconds = received_monotonic_seconds_;
    }
    return data;
}

std::string motor::get_motor_name()
{
    return motor_name;
}

cdc_rx_motor_version_s motor::get_version_snapshot() const
{
    std::lock_guard<std::mutex> state_lock(state_mutex_);
    return version;
}

void motor::set_version(cdc_rx_motor_version_s &v)
{
    std::lock_guard<std::mutex> state_lock(state_mutex_);
    version.id = v.id;
    version.major = v.major;
    version.minor = v.minor;
    version.patch = v.patch;

    // 保留的代码示例（当前未启用）：
    // RCLCPP_INFO(rclcpp::get_logger("livelybot_serial"), "ID: %d, version = %d.%d.%d", version.id, version.major, version.minor, version.patch);
}


void motor::print_version()
{
    const cdc_rx_motor_version_s version_snapshot = get_version_snapshot();
    RCLCPP_INFO(rclcpp::get_logger("livelybot_serial"), "ID: %d, version = %d.%d.%d", version_snapshot.id,
             version_snapshot.major, version_snapshot.minor,
             version_snapshot.patch);
}


void motor::set_type(motor_type t)
{
    std::lock_guard<std::mutex> state_lock(state_mutex_);
    type_ = t;
}

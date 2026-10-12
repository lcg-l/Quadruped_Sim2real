/**
 * @file canboard.cc
 * @brief CAN板类实现
 * @details 实现了CAN板的管理功能，包括CAN端口的初始化、控制和状态获取
 * @author -
 * @version 1.0
 * @date -
 */
#include "livelybot_serial/hardware/canboard.h" // 包含头文件

#include <memory>
#include <utility>

/**
 * @brief 构造函数
 * @param _CANboard_ID CAN板ID
 * @param ser 串口指针向量
 * @details 初始化CAN板，获取CAN端口数量并创建对应数量的canport对象
 */
canboard::canboard(const rclcpp::Node::SharedPtr& node, int _CANboard_ID, std::vector<lively_serial *> *ser,
                   const std::size_t serial_offset) : n(node)
{
    CANport_num = 0;
    if (ser == nullptr)
    {
        error_message_ = "serial transport vector is null";
        RCLCPP_ERROR(rclcpp::get_logger("livelybot_serial"), "CANboard(%d): %s", _CANboard_ID, error_message_.c_str());
        return;
    }

    // 从参数服务器获取CAN端口数量
    if (quadruped_common::get_param(n, "robot/CANboard/No_" + std::to_string(_CANboard_ID) + "_CANboard/CANport_num", CANport_num))
    {
        // 保留的代码示例（当前未启用）：
        // RCLCPP_INFO(rclcpp::get_logger("livelybot_serial"), "Got params CANport_num: %d",CANport_num);
    }
    else
    {
        RCLCPP_ERROR(rclcpp::get_logger("livelybot_serial"), "Faile to get params CANport_num");
        error_message_ = "missing CANport_num parameter";
        return;
    }
    if (CANport_num <= 0)
    {
        error_message_ = "CANport_num must be positive";
        RCLCPP_ERROR(rclcpp::get_logger("livelybot_serial"), "CANboard(%d): %s", _CANboard_ID, error_message_.c_str());
        return;
    }

    // 所有端口验证完成前，由局部对象持有所有权。这使无效或部分构造的通信板具备异常安全性，并避免后续分配失败时泄漏先前端口。
    std::vector<std::unique_ptr<canport>> owned_ports;
    owned_ports.reserve(static_cast<std::size_t>(CANport_num));
    for (size_t j = 1; j <= static_cast<size_t>(CANport_num); j++) // 一个串口对应一个CANport
    {
        const std::size_t serial_index = serial_offset + j - 1U;
        if (serial_index >= ser->size() || (*ser)[serial_index] == nullptr ||
            !(*ser)[serial_index]->is_ready())
        {
            error_message_ = "serial transport vector is too short or contains an unavailable port";
            RCLCPP_ERROR(rclcpp::get_logger("livelybot_serial"), "CANboard(%d) CANport(%zu): %s", _CANboard_ID, j,
                      error_message_.c_str());
            return;
        }
        std::unique_ptr<canport> port(new canport(n, j, _CANboard_ID,
                                                   (*ser)[serial_index]));
        if (!port->is_valid())
        {
            error_message_ = port->error_message();
            RCLCPP_ERROR(rclcpp::get_logger("livelybot_serial"), "CANboard(%d) CANport(%zu): %s", _CANboard_ID, j,
                      error_message_.c_str());
            return;
        }
        owned_ports.push_back(std::move(port));
    }

    CANport.reserve(owned_ports.size());
    for (std::unique_ptr<canport>& owned_port : owned_ports)
    {
        CANport.push_back(owned_port.release());
    }
    valid_ = true;
}

canboard::~canboard()
{
    for (canport *port : CANport)
    {
        delete port;
    }
    CANport.clear();
}

canboard::canboard(canboard&& other) noexcept
    : CANport_num(other.CANport_num), n(other.n),
      CANport(std::move(other.CANport)), valid_(other.valid_),
      error_message_(std::move(other.error_message_))
{
    other.CANport.clear();
    other.valid_ = false;
}

canboard& canboard::operator=(canboard&& other) noexcept
{
    if (this != &other)
    {
        for (canport *port : CANport)
        {
            delete port;
        }
        CANport = std::move(other.CANport);
        CANport_num = other.CANport_num;
        valid_ = other.valid_;
        error_message_ = std::move(other.error_message_);
        other.CANport.clear();
        other.valid_ = false;
    }
    return *this;
}

bool canboard::is_valid() const
{
    return valid_;
}

std::string canboard::error_message() const
{
    return error_message_;
}

/**
 * @brief 获取CAN端口向量
 * @return CAN端口指针向量的引用
 * @details 返回CAN板上所有CAN端口的指针向量
 */
std::vector<canport*>& canboard::get_CANport()
{
    return CANport;
}

/**
 * @brief 获取CAN端口数量
 * @return CAN端口数量
 * @details 返回CAN板上的CAN端口数量
 */
int canboard::get_CANport_num()
{
    return CANport_num;
}

/**
 * @brief 将CAN端口添加到外部向量
 * @param _CANport 外部CAN端口指针向量
 * @details 将当前CAN板的所有CAN端口添加到指定的外部向量中
 */
void canboard::push_CANport(std::vector<canport*> *_CANport)
{
    for (canport *c : CANport)
    {
        _CANport->push_back(c);
    }
}

/**
 * @brief 发送电机控制命令
 * @details 向所有CAN端口发送电机控制命令
 */
bool canboard::motor_send_2()
{
    bool all_ok = true;
    for (canport *c : CANport)
    {
        if (c == nullptr || !c->motor_send_2())
        {
            all_ok = false;
        }
    }
    return all_ok;
}

/**
 * @brief 设置停止
 * @details 向所有CAN端口发送停止命令
 */
bool canboard::set_stop()
{
    bool all_ok = true;
    for (canport *c : CANport)
    {
        if (c == nullptr || !c->set_stop())
        {
            all_ok = false;
        }
    }
    return all_ok;
}

/**
 * @brief 设置复位
 * @details 向所有CAN端口发送复位命令
 */
void canboard::set_reset()
{
    for (canport *c : CANport)
    {
        c->set_reset();
    }
}

/**
 * @brief 设置端口电机数量
 * @return 电压值
 * @details 设置所有CAN端口的电机数量
 */
float canboard::set_port_motor_num()
{
    float v = 0;
    for (canport *c : CANport)
    {
        v = c->set_motor_num();
    }

    return v;
}

/**
 * @brief 发送获取电机状态命令
 * @details 向所有CAN端口发送获取电机状态的命令
 */
bool canboard::send_get_motor_state_cmd()
{
    bool all_ok = !CANport.empty();
    for (canport *c : CANport)
    {
        if (c == nullptr || !c->send_get_motor_state_cmd())
        {
            all_ok = false;
        }
    }
    return all_ok;
}

/**
 * @brief 发送获取电机状态命令2
 * @details 向所有CAN端口发送获取电机状态的命令（类型2）
 */
bool canboard::send_get_motor_state_cmd2()
{
    bool all_ok = !CANport.empty();
    for (canport *c : CANport)
    {
        if (c == nullptr || !c->send_get_motor_state_cmd2())
        {
            all_ok = false;
        }
    }
    return all_ok;
}

/**
 * @brief 发送获取电机版本命令
 * @details 向所有CAN端口发送获取电机版本的命令
 */
void canboard::send_get_motor_version_cmd()
{
    for (canport *c : CANport)
    {
        c->send_get_motor_version_cmd();
    }
}

/**
 * @brief 设置功能版本
 * @param v 功能版本
 * @details 向所有CAN端口设置功能版本
 */
void canboard::set_fun_v(fun_version v)
{
    for (canport *c : CANport)
    {
        c->set_fun_v(v);
    }
}

/**
 * @brief 设置数据复位
 * @details 向所有CAN端口发送数据复位命令
 */
void canboard::set_data_reset()
{
    for (canport *c : CANport)
    {
        c->set_data_reset();
    }
}

/**
 * @brief 设置复位零位
 * @details 向所有CAN端口发送复位零位命令，并执行相关操作
 */
void canboard::set_reset_zero()
{
    for (canport *c : CANport)
    {
        // 发送多次复位命令
        for (int i = 0; i < 5; i++)
        {
            c->set_reset();
            c->motor_send_2();
            rclcpp::sleep_for(std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::duration<double>(0.1)));
        }
        rclcpp::sleep_for(std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::duration<double>(1)));

        // 设置复位零位并写入配置
        if (c->set_reset_zero() == 0)
        {
            c->set_conf_write();
        }

        // 再次发送复位命令
        c->set_reset();
        c->motor_send_2();
        rclcpp::sleep_for(std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::duration<double>(1)));
        c->motor_send_2();
        rclcpp::sleep_for(std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::duration<double>(1)));
    }
}

/**
 * @brief 设置电机运行零位
 * @details 向所有CAN端口发送电机运行零位命令
 */
void canboard::set_motor_runzero()
{
    for (canport *c : CANport)
    {
        c->set_motor_runzero();
    }
}

/**
 * @brief 设置超时时间
 * @param t_ms 超时时间（毫秒）
 * @details 向所有CAN端口设置超时时间
 */
void canboard::set_time_out(int16_t t_ms)
{
    for (canport *c : CANport)
    {
        c->set_time_out(t_ms);
    }
}

/**
 * @brief 设置指定端口的超时时间
 * @param portx 端口索引
 * @param t_ms 超时时间（毫秒）
 * @details 向指定的CAN端口设置超时时间
 */
void canboard::set_time_out(uint8_t portx, int16_t t_ms)
{
    CANport[portx]->set_time_out(t_ms);
}

/**
 * @brief CAN板引导加载程序
 * @details 执行CAN板的引导加载程序操作
 */
void canboard::canboard_bootloader()
{
    CANport[0]->canboard_bootloader();
}

/**
 * @brief CAN板FDCAN复位
 * @details 执行CAN板的FDCAN复位操作
 */
void canboard::canboard_fdcan_reset()
{
    CANport[0]->canboard_fdcan_reset();
}

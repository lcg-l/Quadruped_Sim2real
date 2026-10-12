#ifndef _CANBOARD_H_
#define _CANBOARD_H_

/*
 * CAN 控制板类：管理 CAN 端口和电机通信。
 * 负责 CAN 总线上的电机命令发送、状态接收和控制板配置。
 */

#include <iostream>
#include <vector>
#include "livelybot_serial/hardware/canport.h"
#include <quadruped_common/parameters.h>
#include <cstddef>
#include <string>


class canboard
{
private:
    int CANport_num;  // CAN 端口数量
    rclcpp::Node::SharedPtr n;  // ROS 节点句柄
    std::vector<canport*> CANport;  // CAN 端口指针向量
    bool valid_ = false;
    std::string error_message_;

public:
    canboard(const rclcpp::Node::SharedPtr& node, int _CANboard_ID, std::vector<lively_serial *> *ser,
             std::size_t serial_offset = 0U);  // 构造函数
    ~canboard();  // 析构函数
    canboard(const canboard&) = delete;
    canboard& operator=(const canboard&) = delete;
    canboard(canboard&& other) noexcept;
    canboard& operator=(canboard&& other) noexcept;
    bool is_valid() const;
    std::string error_message() const;

    std::vector<canport*>& get_CANport();  // 获取 CAN 端口
    int get_CANport_num();  // 获取 CAN 端口数量
    void push_CANport(std::vector<canport*> *_CANport);  // 添加 CAN 端口
    bool motor_send_2();  // 发送电机命令
    bool set_stop();  // 设置停止
    void set_reset();  // 设置重置
    float set_port_motor_num();  // 设置端口电机数量
    bool send_get_motor_state_cmd();  // 发送获取电机状态命令
    bool send_get_motor_state_cmd2();  // 发送获取电机状态命令2
    void send_get_motor_version_cmd();  // 发送获取电机版本命令
    void set_fun_v(fun_version v);  // 设置功能版本
    void set_data_reset();  // 设置数据重置
    void set_reset_zero();  // 设置重置零点
    void set_motor_runzero();  // 设置电机运行零点
    void set_time_out(int16_t t_ms);  // 设置超时时间
    void set_time_out(uint8_t portx, int16_t t_ms);  // 设置端口超时时间
    void canboard_bootloader();  // CAN 板引导加载器
    void canboard_fdcan_reset();  // CAN 板 FDCAN 重置
};
#endif

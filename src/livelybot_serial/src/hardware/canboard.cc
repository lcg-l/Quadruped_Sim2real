/**
 * @file canboard.cc
 * @brief CAN板类实现
 * @details 实现了CAN板的管理功能，包括CAN端口的初始化、控制和状态获取
 * @author -  
 * @version 1.0
 * @date -  
 */
#include "canboard.h" // 包含头文件

/**
 * @brief 构造函数
 * @param _CANboard_ID CAN板ID
 * @param ser 串口指针向量
 * @details 初始化CAN板，获取CAN端口数量并创建对应数量的canport对象
 */
canboard::canboard(int _CANboard_ID, std::vector<lively_serial *> *ser)
{
    // 从参数服务器获取CAN端口数量
    if (n.getParam("robot/CANboard/No_" + std::to_string(_CANboard_ID) + "_CANboard/CANport_num", CANport_num))
    {
        // ROS_INFO("Got params CANport_num: %d",CANport_num);
    }
    else
    {
        ROS_ERROR("Faile to get params CANport_num");
    }
    
    // 为每个CAN端口创建canport对象
    for (size_t j = 1; j <= CANport_num; j++) // 一个串口对应一个CANport
    {
        CANport.push_back(new canport(j, _CANboard_ID, (*ser)[(_CANboard_ID - 1) * CANport_num + j - 1]));
    }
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
void canboard::motor_send_2()
{
    for (canport *c : CANport)
    {
        c->motor_send_2();
    }
}

/**
 * @brief 设置停止
 * @details 向所有CAN端口发送停止命令
 */
void canboard::set_stop()
{
    for (canport *c : CANport)
    {
        c->set_stop();
    }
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
void canboard::send_get_motor_state_cmd()
{
    for (canport *c : CANport)
    {
        c->send_get_motor_state_cmd();
    }
}

/**
 * @brief 发送获取电机状态命令2
 * @details 向所有CAN端口发送获取电机状态的命令（类型2）
 */
void canboard::send_get_motor_state_cmd2()
{
    for (canport *c : CANport)
    {
        c->send_get_motor_state_cmd2();
    }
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
            ros::Duration(0.1).sleep();
        }
        ros::Duration(1).sleep();
        
        // 设置复位零位并写入配置
        if (c->set_reset_zero() == 0)
        {
            c->set_conf_write();
        }
        
        // 再次发送复位命令
        c->set_reset();
        c->motor_send_2();
        ros::Duration(1).sleep();
        c->motor_send_2();
        ros::Duration(1).sleep();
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
/**
 * @file canport.cc
 * @brief CAN端口类实现
 * @details 实现了CAN端口的管理功能，包括电机控制、命令发送、状态获取等
 * @author -  
 * @version 1.0
 * @date -  
 */
#include "canport.h" // 包含头文件

/**
 * @brief 构造函数
 * @param _CANport_num CAN端口号
 * @param _CANboard_num CAN板号
 * @param _ser 串口指针
 * @details 初始化CAN端口，获取电机数量和ID，创建电机对象
 */
canport::canport(int _CANport_num, int _CANboard_num, lively_serial *_ser) : ser(_ser)
{
    // 保存CAN板ID和CAN端口ID
    canboard_id = _CANboard_num;
    canport_id = _CANport_num;
    
    // 从参数服务器获取电机数量
    if (n.getParam("robot/CANboard/No_" + std::to_string(_CANboard_num) + "_CANboard/CANport/CANport_" + std::to_string(_CANport_num) + "/motor_num", motor_num))
    {
        // ROS_INFO("Got params motor_num: %d",motor_num);
    }
    else
    {
        ROS_ERROR("Faile to get params motor_num");
    }

    // 检查电机数量是否超过最大值
    if (PORT_MOTOR_NUM_MAX < motor_num)
    {
        ROS_ERROR("Too many motors, Supports up to %d motors, but there are actually %d motors", PORT_MOTOR_NUM_MAX, motor_num);
        exit(-1);
    }        

    // 获取每个电机的ID
    for (int i = 1; i <= motor_num; i++)
    {
        int temp_id = 0;
        if (n.getParam("robot/CANboard/No_" + std::to_string(_CANboard_num) + "_CANboard/CANport/CANport_" + std::to_string(_CANport_num) + "/motor/motor" + std::to_string(i) + "/id", temp_id))
        {
            port_motor_id.push_back(temp_id);
            if (id_max < temp_id)
            {
                id_max = temp_id;
            }
        }
        else
        {
            ROS_ERROR("Faile to get params id");
        }
    }
    
    // 创建电机对象
    for (size_t i = 1; i <= motor_num; i++)
    {
        Motors.push_back(new motor(i, _CANport_num, _CANboard_num, &cdc_tr_message, id_max));
    }
    
    // 构建电机ID到电机对象的映射
    for (motor *m : Motors)
    {
        Map_Motors_p.insert(std::pair<int, motor *>(m->get_motor_id(), m));
    }
    
    // 初始化串口相关参数
    ser->init_map_motor(&Map_Motors_p);
    ser->port_version_init(&port_version);
    ser->port_motors_id_init(&motors_id, &mode_flag);
    ser->port_fun_v_init(&fun_v);
}

/**
 * @brief 设置电机数量
 * @return 端口版本
 * @details 向CAN端口发送设置电机数量的命令，并等待响应
 */
float canport::set_motor_num()
{
    // 设置命令类型
    if (cdc_tr_message.head.s.cmd != MODE_SET_NUM)
    {
        cdc_tr_message.head.s.head = 0XF7;
        cdc_tr_message.head.s.cmd = MODE_SET_NUM;
        cdc_tr_message.head.s.len = 1;
        memset(&cdc_tr_message.data, 0, cdc_tr_message.head.s.len);
    }

    // 设置电机数量
    cdc_tr_message.data.data[0] = motor_num;
    
    int t = 0;
    #define MAX_DALAY 1000  // 单位ms
    while (t++ < MAX_DALAY)
    {
        motor_send_2();
        ros::Duration(0.02).sleep();
        if (port_version >= 2)
        {
            // ROS_INFO("\033[1;32m ttt %d\033[0m", t);
            break;
        }
    }

    // 检查是否成功获取版本信息
    if (t < MAX_DALAY)
    {
        ROS_INFO("\033[1;32mCANboard(%d) version is: v%.1f\033[0m", canboard_id, port_version);
    }
    else
    {
        ROS_ERROR("CANboard(%d) CANport(%d) Connection disconnected!!!", canboard_id, canport_id);
    }

    return port_version;
}

/**
 * @brief 设置所有电机复位零位
 * @return 成功返回0，失败返回1
 * @details 向所有电机发送复位零位的命令，并等待响应
 */
int canport::set_reset_zero()
{
    // 设置命令类型
    if (cdc_tr_message.head.s.cmd != MODE_RESET_ZERO)
    {
        cdc_tr_message.head.s.head = 0XF7;
        cdc_tr_message.head.s.cmd = MODE_RESET_ZERO;
        cdc_tr_message.head.s.len = 1;
        memset(&cdc_tr_message.data, 0, cdc_tr_message.head.s.len);
    }
    // 设置为所有电机(0x7f)
    cdc_tr_message.data.data[0] = 0x7f;

    int t = 0;
    int num = 0;
    int max_delay = 10000;
    motors_id.clear();
    mode_flag = 0;
    while (t++ < max_delay)
    {
        motor_send_2();
        ros::Duration(0.02).sleep();
        num = 0;
        if (mode_flag == MODE_RESET_ZERO)
        {
            for (int i = 1; i <= motor_num; i++)
            {
                int id = port_motor_id[i - 1];
                if (motors_id.count(id) == 1)
                {
                    ++num;
                }
            }
        }

        if (num == motor_num)
        {
            break;
        }
    }

    // 检查是否所有电机都成功复位零位
    if (num == motor_num)
    {
        ROS_INFO("\033[1;32mMotor zero position reset successfully, waiting for the motor to save the settings.\033[0m");
        return 0;
    }
    else 
    {
        ROS_ERROR("Motor reset to zero position failed.");
        return 1;
    }
}

/**
 * @brief 设置指定电机复位零位
 * @param id 电机ID
 * @return 成功返回0，失败返回1
 * @details 向指定电机发送复位零位的命令，并等待响应
 */
int canport::set_reset_zero(int id)
{
    // 设置命令类型
    if (cdc_tr_message.head.s.cmd != MODE_RESET_ZERO)
    {
        cdc_tr_message.head.s.head = 0XF7;
        cdc_tr_message.head.s.cmd = MODE_RESET_ZERO;
        cdc_tr_message.head.s.len = 1;
        memset(&cdc_tr_message.data, 0, cdc_tr_message.head.s.len);
    }
    // 设置电机ID
    cdc_tr_message.data.data[0] = id;

    int t = 0;
    int max_delay = 10000;
    motors_id.clear();
    mode_flag = 0;
    while (t++ < max_delay)
    {
        motor_send_2();
        ros::Duration(0.02).sleep();
        if (mode_flag == MODE_RESET_ZERO && motors_id.count(id) == 1)
        {
            return 0;
        }
    }

    return 1;
}

/**
 * @brief 设置停止
 * @details 向所有电机发送停止命令
 */
void canport::set_stop()
{
    // 设置命令类型
    if (cdc_tr_message.head.s.cmd != MODE_STOP)
    {
        cdc_tr_message.head.s.head = 0XF7;
        cdc_tr_message.head.s.cmd = MODE_STOP;
        cdc_tr_message.head.s.len = 1;
        memset(&cdc_tr_message.data, 0, cdc_tr_message.head.s.len);
    }
    // 设置为所有电机(0x7f)
    cdc_tr_message.data.data[0] = 0x7f;
    motor_send_2();
}

/**
 * @brief 设置电机运行零位
 * @details 向所有电机发送运行零位的命令
 */
void canport::set_motor_runzero()
{
    // 设置命令类型
    if (cdc_tr_message.head.s.cmd != MODE_RUNZERO)
    {
        cdc_tr_message.head.s.head = 0XF7;
        cdc_tr_message.head.s.cmd = MODE_RUNZERO;
        cdc_tr_message.head.s.len = 1;
        memset(&cdc_tr_message.data, 0, cdc_tr_message.head.s.len);
    }
    // 设置为所有电机(0x7f)
    cdc_tr_message.data.data[0] = 0x7f;

    motor_send_2();
}

/**
 * @brief 设置复位
 * @details 向所有电机发送复位命令，发送三次确保执行
 */
void canport::set_reset()
{
    // 设置命令类型
    if (cdc_tr_message.head.s.cmd != MODE_RESET)
    {
        cdc_tr_message.head.s.head = 0XF7;
        cdc_tr_message.head.s.cmd = MODE_RESET;
        cdc_tr_message.head.s.len = 1;
        memset(&cdc_tr_message.data, 0, cdc_tr_message.head.s.len);
    }
    // 设置为所有电机(0x7f)
    cdc_tr_message.data.data[0] = 0x7f;
    motor_send_2();
    motor_send_2();
    motor_send_2();
}

/**
 * @brief 设置指定电机复位
 * @param id 电机ID
 * @details 向指定电机发送复位命令，避免影响同端口其它电机
 */
void canport::set_reset(int id)
{
    // 设置命令类型
    if (cdc_tr_message.head.s.cmd != MODE_RESET)
    {
        cdc_tr_message.head.s.head = 0XF7;
        cdc_tr_message.head.s.cmd = MODE_RESET;
        cdc_tr_message.head.s.len = 1;
        memset(&cdc_tr_message.data, 0, cdc_tr_message.head.s.len);
    }
    cdc_tr_message.data.data[0] = id;
    motor_send_2();
    motor_send_2();
    motor_send_2();
}

/**
 * @brief 设置配置写入
 * @details 向所有电机发送配置写入命令，并等待响应
 */
void canport::set_conf_write()
{
    // 设置命令类型
    if (cdc_tr_message.head.s.cmd != MODE_CONF_WRITE)
    {
        cdc_tr_message.head.s.head = 0XF7;
        cdc_tr_message.head.s.cmd = MODE_CONF_WRITE;
        cdc_tr_message.head.s.len = 1;
        memset(&cdc_tr_message.data, 0, cdc_tr_message.head.s.len);
    }
    // 设置为所有电机(0x7f)
    cdc_tr_message.data.data[0] = 0x7f;

    int t = 0;
    int num = 0;
    int max_delay = 10000;
    motors_id.clear();
    mode_flag = 0;
    while (t++ < max_delay)
    {
        motor_send_2();
        ros::Duration(0.02).sleep();
        num = 0;
        if (mode_flag == MODE_CONF_WRITE)
        {
            for (int i = 1; i <= motor_num; i++)
            {
                int id = port_motor_id[i - 1];
                if (motors_id.count(id) == 1)
                {
                    ++num;
                }
            }
        }

        if (num == motor_num)
        {
            break;
        }
    }

    // 检查是否所有电机都成功写入配置
    if (num == motor_num)
    {
        ROS_INFO("\033[1;32mSettings saved successfully.\033[0m");
    }
    else 
    {
        ROS_INFO("\033[1;32mFailed to save settings.\033[0m");
        exit(-1);
    }
}

/**
 * @brief 设置指定电机配置写入
 * @param id 电机ID
 * @return 成功返回0，失败返回1
 * @details 向指定电机发送配置写入命令，并等待响应
 */
int canport::set_conf_write(int id)
{
    // 设置命令类型
    if (cdc_tr_message.head.s.cmd != MODE_CONF_WRITE)
    {
        cdc_tr_message.head.s.head = 0XF7;
        cdc_tr_message.head.s.cmd = MODE_CONF_WRITE;
        cdc_tr_message.head.s.len = 1;
        memset(&cdc_tr_message.data, 0, cdc_tr_message.head.s.len);
    }
    // 设置电机ID
    cdc_tr_message.data.data[0] = id;

    int t = 0;
    int max_delay = 10000;
    motors_id.clear();
    mode_flag = 0;
    while (t++ < max_delay)
    {
        motor_send_2();
        ros::Duration(0.02).sleep();
        if (mode_flag == MODE_CONF_WRITE && motors_id.count(id) == 1)
        {
            return 0;
        }
    }

    return 1;
}

/**
 * @brief 发送获取电机状态命令
 * @details 向所有电机发送获取状态的命令
 */
void canport::send_get_motor_state_cmd()
{
    // 设置命令类型
    if (cdc_tr_message.head.s.cmd != MODE_MOTOR_STATE)
    {
        cdc_tr_message.head.s.head = 0XF7;
        cdc_tr_message.head.s.cmd = MODE_MOTOR_STATE;
        cdc_tr_message.head.s.len = 1;
        memset(&cdc_tr_message.data, 0, cdc_tr_message.head.s.len);
    }
    // 设置为所有电机(0x7f)
    cdc_tr_message.data.data[0] = 0x7f;
    motor_send_2();
}

/**
 * @brief 发送获取电机状态命令2
 * @details 向所有电机发送获取状态的命令（类型2）
 */
void canport::send_get_motor_state_cmd2()
{
    // 设置命令类型
    if (cdc_tr_message.head.s.cmd != MODE_MOTOR_STATE2)
    {
        cdc_tr_message.head.s.head = 0XF7;
        cdc_tr_message.head.s.cmd = MODE_MOTOR_STATE2;
        cdc_tr_message.head.s.len = 1;
        memset(&cdc_tr_message.data, 0, cdc_tr_message.head.s.len);
    }
    // 设置为所有电机(0x7f)
    cdc_tr_message.data.data[0] = 0x7f;
    motor_send_2();
}

/**
 * @brief 发送获取电机版本命令
 * @details 向所有电机发送获取版本的命令
 */
void canport::send_get_motor_version_cmd()
{
    // 设置命令类型
    if (cdc_tr_message.head.s.cmd != MODE_MOTOR_VERSION)
    {
        cdc_tr_message.head.s.head = 0XF7;
        cdc_tr_message.head.s.cmd = MODE_MOTOR_VERSION;
        cdc_tr_message.head.s.len = 1;
        memset(&cdc_tr_message.data, 0, cdc_tr_message.head.s.len);
    }
    // 设置为所有电机(0x7f)
    cdc_tr_message.data.data[0] = 0x7f;
    motor_send_2();
}

/**
 * @brief 设置功能版本
 * @param v 功能版本
 * @details 向CAN端口发送设置功能版本的命令，并等待响应
 */
void canport::set_fun_v(fun_version v)
{
    // 设置命令类型
    if (cdc_tr_message.head.s.cmd != MODE_FUN_V)
    {
        cdc_tr_message.head.s.head = 0XF7;
        cdc_tr_message.head.s.cmd = MODE_FUN_V;
        cdc_tr_message.head.s.len = 1;
        memset(&cdc_tr_message.data, 0, cdc_tr_message.head.s.len);
    }
    // 设置功能版本
    cdc_tr_message.data.data[0] = v;

    int t = 0;
    #define MAX_DALAY 1000  // 单位ms
    while (t++ < MAX_DALAY)
    {
        motor_send_2();
        ros::Duration(0.02).sleep();
        if (v == fun_v)
        {
            // ROS_INFO("\033[1;32m ttt %d\033[0m", t);
            break;
        }
    }

    // 检查是否成功设置功能版本
    if (t == MAX_DALAY)
    {
        ROS_ERROR("CANboard(%d) CANport(%d) fun_v err!!!", canboard_id, canport_id);
    }
}

/**
 * @brief 设置数据复位
 * @details 重置CDC传输消息数据
 */
void canport::set_data_reset()
{
    memset(cdc_tr_message.data.data, 0xFFFFFFFF, CDC_TR_MESSAGE_DATA_LEN / sizeof(int));
}

/**
 * @brief 设置超时时间
 * @param t_ms 超时时间（毫秒）
 * @details 向所有电机发送设置超时时间的命令
 */
void canport::set_time_out(int16_t t_ms)
{
    // 设置命令类型
    if (cdc_tr_message.head.s.cmd != MODE_TIME_OUT)
    {
        cdc_tr_message.head.s.head = 0XF7;
        cdc_tr_message.head.s.cmd = MODE_TIME_OUT;
        cdc_tr_message.head.s.len = motor_num * 2;
        memset(&cdc_tr_message.data, 0, cdc_tr_message.head.s.len);
    }

    // 设置每个电机的超时时间
    for (int i = 0; i < motor_num; i++)
    {
        cdc_tr_message.data.timeout[i] = t_ms;
    }

    motor_send_2();
}

/**
 * @brief 将电机添加到外部向量
 * @param _Motors 外部电机指针向量
 * @details 将当前CAN端口的所有电机添加到指定的外部向量中
 */
void canport::puch_motor(std::vector<motor *> *_Motors)
{
    for (motor *m : Motors)
    {
        _Motors->push_back(m);
    }
}

/**
 * @brief 发送电机命令
 * @details 通过串口发送CDC传输消息
 */
void canport::motor_send_2()
{
    ser->send_2(&cdc_tr_message);
}

/**
 * @brief 获取电机数量
 * @return 电机数量
 * @details 返回当前CAN端口的电机数量
 */
int canport::get_motor_num()
{
    return motor_num;
}

/**
 * @brief 获取CAN板ID
 * @return CAN板ID
 * @details 返回当前CAN端口所属的CAN板ID
 */
int canport::get_canboard_id()
{
    return canboard_id;
}

/**
 * @brief 获取CAN端口ID
 * @return CAN端口ID
 * @details 返回当前CAN端口的ID
 */
int canport::get_canport_id()
{
    return canport_id;
}

/**
 * @brief CAN板引导加载程序
 * @details 向CAN板发送引导加载程序命令，发送三次确保执行
 */
void canport::canboard_bootloader()
{
    // 设置命令类型
    if (cdc_tr_message.head.s.cmd != MODE_BOOTLOADER)
    {
        cdc_tr_message.head.s.head = 0XF7;
        cdc_tr_message.head.s.cmd = MODE_BOOTLOADER;
        cdc_tr_message.head.s.len = 1;
        memset(&cdc_tr_message.data, 0, cdc_tr_message.head.s.len);
    }
    
    // 发送三次命令确保执行
    motor_send_2();
    motor_send_2();
    motor_send_2();
}

/**
 * @brief CAN板FDCAN复位
 * @details 向CAN板发送FDCAN复位命令，发送三次确保执行
 */
void canport::canboard_fdcan_reset()
{
    // 设置命令类型
    if (cdc_tr_message.head.s.cmd != MODE_FDCAN_RESET)
    {
        cdc_tr_message.head.s.head = 0XF7;
        cdc_tr_message.head.s.cmd = MODE_FDCAN_RESET;
        cdc_tr_message.head.s.len = 1;
        memset(&cdc_tr_message.data, 0, cdc_tr_message.head.s.len);
    }
    
    // 发送三次命令确保执行
    motor_send_2();
    motor_send_2();
    motor_send_2();
}
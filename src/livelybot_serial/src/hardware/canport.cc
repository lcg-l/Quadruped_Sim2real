/**
 * @file canport.cc
 * @brief CAN端口类实现
 * @details 实现了CAN端口的管理功能，包括电机控制、命令发送、状态获取等
 * @author -
 * @version 1.0
 * @date -
 */
#include "livelybot_serial/hardware/canport.h" // 包含头文件

#include <memory>

/**
 * @brief 构造函数
 * @param _CANport_num CAN端口号
 * @param _CANboard_num CAN板号
 * @param _ser 串口指针
 * @details 初始化CAN端口，获取电机数量和ID，创建电机对象
 */
canport::canport(const rclcpp::Node::SharedPtr& node, int _CANport_num, int _CANboard_num, lively_serial *_ser) : n(node), ser(_ser)
{
    // 保存CAN板ID和CAN端口ID
    canboard_id = _CANboard_num;
    canport_id = _CANport_num;

    if (ser == nullptr || !ser->is_ready())
    {
        error_message_ = "CAN port has no ready serial transport";
        RCLCPP_ERROR(rclcpp::get_logger("livelybot_serial"), "CANboard(%d) CANport(%d): %s", canboard_id, canport_id,
                  error_message_.c_str());
        return;
    }

    // 从参数服务器获取电机数量
    if (quadruped_common::get_param(n, "robot/CANboard/No_" + std::to_string(_CANboard_num) + "_CANboard/CANport/CANport_" + std::to_string(_CANport_num) + "/motor_num", motor_num))
    {
        // 保留的代码示例（当前未启用）：
        // RCLCPP_INFO(rclcpp::get_logger("livelybot_serial"), "Got params motor_num: %d",motor_num);
    }
    else
    {
        RCLCPP_ERROR(rclcpp::get_logger("livelybot_serial"), "Faile to get params motor_num");
        error_message_ = "missing motor_num parameter";
        return;
    }

    // 检查电机数量是否超过最大值
    if (PORT_MOTOR_NUM_MAX < motor_num)
    {
        RCLCPP_ERROR(rclcpp::get_logger("livelybot_serial"), "Too many motors, Supports up to %d motors, but there are actually %d motors", PORT_MOTOR_NUM_MAX, motor_num);
        error_message_ = "motor_num exceeds PORT_MOTOR_NUM_MAX";
        return;
    }

    if (motor_num <= 0)
    {
        error_message_ = "motor_num must be positive";
        RCLCPP_ERROR(rclcpp::get_logger("livelybot_serial"), "CANboard(%d) CANport(%d): %s", canboard_id, canport_id,
                  error_message_.c_str());
        return;
    }

    // 获取每个电机的ID
    for (int i = 1; i <= motor_num; i++)
    {
        int temp_id = 0;
        if (quadruped_common::get_param(n, "robot/CANboard/No_" + std::to_string(_CANboard_num) + "_CANboard/CANport/CANport_" + std::to_string(_CANport_num) + "/motor/motor" + std::to_string(i) + "/id", temp_id))
        {
            port_motor_id.push_back(temp_id);
            if (id_max < temp_id)
            {
                id_max = temp_id;
            }
        }
        else
        {
            RCLCPP_ERROR(rclcpp::get_logger("livelybot_serial"), "Faile to get params id");
            error_message_ = "missing motor id parameter";
            return;
        }
    }

    std::unordered_set<int> seen_ids;
    for (const int motor_id : port_motor_id)
    {
        if (motor_id <= 0 || motor_id > 127 || !seen_ids.insert(motor_id).second)
        {
            error_message_ = "motor id is invalid or duplicated";
            RCLCPP_ERROR(rclcpp::get_logger("livelybot_serial"), "CANboard(%d) CANport(%d): %s", canboard_id, canport_id,
                      error_message_.c_str());
            return;
        }
    }
    // 现有最大命令元素是五字段 PD 记录。若最高电机编号会超出固定的 256 字节 CDC 负载，则拒绝该拓扑；否则看似有效的高 CAN 编号可能导致命令暂存写越界。
    constexpr int kMaxCommandMotorId =
        CDC_TR_MESSAGE_DATA_LEN / static_cast<int>(sizeof(motor_pos_val_tqe_rpd_s));
    if (id_max > kMaxCommandMotorId)
    {
        error_message_ = "motor id exceeds the fixed CDC command payload capacity";
        RCLCPP_ERROR(rclcpp::get_logger("livelybot_serial"), "CANboard(%d) CANport(%d): %s (max id %d)",
                  canboard_id, canport_id, error_message_.c_str(),
                  kMaxCommandMotorId);
        return;
    }

    // 整个端口验证完成前，由局部 unique_ptr 持有所有权。构造异常（例如 ROS 发布器分配失败）不得泄漏先前槽位创建的电机。
    std::vector<std::unique_ptr<motor>> owned_motors;
    owned_motors.reserve(static_cast<std::size_t>(motor_num));
    for (size_t i = 1; i <= static_cast<size_t>(motor_num); i++)
    {
        owned_motors.emplace_back(new motor(n, i, _CANport_num, _CANboard_num,
                                             &cdc_tr_message, id_max,
                                             &command_mutex_));
    }

    // 构建电机ID到电机对象的映射
    for (const std::unique_ptr<motor>& owned_motor : owned_motors)
    {
        motor *m = owned_motor.get();
        if (m == nullptr || !m->is_valid() ||
            Map_Motors_p.find(m->get_motor_id()) != Map_Motors_p.end())
        {
            error_message_ = (m != nullptr && !m->is_valid())
                                  ? m->error_message()
                                  : "failed to construct a unique motor map";
            RCLCPP_ERROR(rclcpp::get_logger("livelybot_serial"), "CANboard(%d) CANport(%d): %s", canboard_id, canport_id,
                      error_message_.c_str());
            return;
        }
        Map_Motors_p.insert(std::pair<int, motor *>(m->get_motor_id(), m));
    }

    // 初始化串口相关参数时，owned_motors 仍应拥有所有对象。若复制接收映射时分配内存并抛异常，临时所有者会清理全部电机，且此时尚未启动串口接收线程。
    ser->init_map_motor(&Map_Motors_p);
    ser->port_version_init(&port_version);
    ser->port_motors_id_init(&motors_id, &mode_flag);
    ser->port_state_mutex_init(&state_mutex_);
    ser->port_fun_v_init(&fun_v);

    Motors.reserve(owned_motors.size());
    for (std::unique_ptr<motor>& owned_motor : owned_motors)
    {
        Motors.push_back(owned_motor.release());
    }
    valid_ = true;
}

canport::~canport()
{
    // 销毁拓扑前，robot 会等待接收线程结束，因此此处不会再有串口回调持有这些电机地址。
    for (motor *m : Motors)
    {
        delete m;
    }
    Motors.clear();
    Map_Motors_p.clear();
}

bool canport::is_valid() const
{
    return valid_;
}

std::string canport::error_message() const
{
    return error_message_;
}

/**
 * @brief 设置电机数量
 * @return 端口版本
 * @details 向CAN端口发送设置电机数量的命令，并等待响应
 */
float canport::set_motor_num()
{
    std::lock_guard<std::mutex> command_lock(command_mutex_);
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
    {
        std::lock_guard<std::mutex> state_lock(state_mutex_);
        port_version = 0.0f;
    }

    int t = 0;
    #define MAX_DALAY 1000  // 单位ms
    while (t++ < MAX_DALAY)
    {
        if (!motor_send_2_unlocked())
        {
            break;
        }
        rclcpp::sleep_for(std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::duration<double>(0.02)));
        std::lock_guard<std::mutex> state_lock(state_mutex_);
        if (port_version >= 2)
        {
            // 保留的代码示例（当前未启用）：
            // RCLCPP_INFO(rclcpp::get_logger("livelybot_serial"), "\033[1;32m ttt %d\033[0m", t);
            break;
        }
    }

    // 检查是否成功获取版本信息
    float version = 0.0f;
    {
        std::lock_guard<std::mutex> state_lock(state_mutex_);
        version = port_version;
    }
    if (version >= 2.0f)
    {
        RCLCPP_INFO(rclcpp::get_logger("livelybot_serial"), "\033[1;32mCANboard(%d) version is: v%.1f\033[0m", canboard_id, version);
    }
    else
    {
        RCLCPP_ERROR(rclcpp::get_logger("livelybot_serial"), "CANboard(%d) CANport(%d) Connection disconnected!!!", canboard_id, canport_id);
    }

    return version;
}

/**
 * @brief 设置所有电机复位零位
 * @return 成功返回0，失败返回1
 * @details 向所有电机发送复位零位的命令，并等待响应
 */
int canport::set_reset_zero()
{
    std::lock_guard<std::mutex> command_lock(command_mutex_);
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
    {
        std::lock_guard<std::mutex> state_lock(state_mutex_);
        motors_id.clear();
        mode_flag = 0;
    }
    while (t++ < max_delay)
    {
        motor_send_2_unlocked();
        rclcpp::sleep_for(std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::duration<double>(0.02)));
        num = 0;
        std::lock_guard<std::mutex> state_lock(state_mutex_);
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
        RCLCPP_INFO(rclcpp::get_logger("livelybot_serial"), "\033[1;32mMotor zero position reset successfully, waiting for the motor to save the settings.\033[0m");
        return 0;
    }
    else
    {
        RCLCPP_ERROR(rclcpp::get_logger("livelybot_serial"), "Motor reset to zero position failed.");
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
    std::lock_guard<std::mutex> command_lock(command_mutex_);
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
    {
        std::lock_guard<std::mutex> state_lock(state_mutex_);
        motors_id.clear();
        mode_flag = 0;
    }
    while (t++ < max_delay)
    {
        motor_send_2_unlocked();
        rclcpp::sleep_for(std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::duration<double>(0.02)));
        std::lock_guard<std::mutex> state_lock(state_mutex_);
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
bool canport::set_stop(const std::chrono::milliseconds io_lock_timeout)
{
    std::lock_guard<std::mutex> lock(command_mutex_);
    // MODE_STOP 的现有广播目标会停止此 CAN 端口上的全部电机。始终重建单字节帧，避免上一条命令的负载长度或目标标志混入停止事务。
    livelybot_serial::protocol::prepare_stop_command(cdc_tr_message);
    return motor_send_2_unlocked(io_lock_timeout);
}

/**
 * @brief 设置电机运行零位
 * @details 向所有电机发送运行零位的命令
 */
void canport::set_motor_runzero()
{
    std::lock_guard<std::mutex> command_lock(command_mutex_);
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

    motor_send_2_unlocked();
}

/**
 * @brief 设置复位
 * @details 向所有电机发送复位命令，发送三次确保执行
 */
void canport::set_reset()
{
    std::lock_guard<std::mutex> command_lock(command_mutex_);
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
    motor_send_2_unlocked();
    motor_send_2_unlocked();
    motor_send_2_unlocked();
}

/**
 * @brief 设置指定电机复位
 * @param id 电机ID
 * @details 向指定电机发送复位命令，避免影响同端口其它电机
 */
void canport::set_reset(int id)
{
    std::lock_guard<std::mutex> command_lock(command_mutex_);
    // 设置命令类型
    if (cdc_tr_message.head.s.cmd != MODE_RESET)
    {
        cdc_tr_message.head.s.head = 0XF7;
        cdc_tr_message.head.s.cmd = MODE_RESET;
        cdc_tr_message.head.s.len = 1;
        memset(&cdc_tr_message.data, 0, cdc_tr_message.head.s.len);
    }
    cdc_tr_message.data.data[0] = id;
    motor_send_2_unlocked();
    motor_send_2_unlocked();
    motor_send_2_unlocked();
}

/**
 * @brief 设置配置写入
 * @details 向所有电机发送配置写入命令，并等待响应
 */
void canport::set_conf_write()
{
    std::lock_guard<std::mutex> command_lock(command_mutex_);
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
    {
        std::lock_guard<std::mutex> state_lock(state_mutex_);
        motors_id.clear();
        mode_flag = 0;
    }
    while (t++ < max_delay)
    {
        motor_send_2_unlocked();
        rclcpp::sleep_for(std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::duration<double>(0.02)));
        num = 0;
        std::lock_guard<std::mutex> state_lock(state_mutex_);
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
        RCLCPP_INFO(rclcpp::get_logger("livelybot_serial"), "\033[1;32mSettings saved successfully.\033[0m");
    }
    else
    {
        RCLCPP_INFO(rclcpp::get_logger("livelybot_serial"), "\033[1;32mFailed to save settings.\033[0m");
        RCLCPP_ERROR(rclcpp::get_logger("livelybot_serial"), "CANboard(%d) CANport(%d) configuration write timed out",
                  canboard_id, canport_id);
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
    std::lock_guard<std::mutex> command_lock(command_mutex_);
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
    {
        std::lock_guard<std::mutex> state_lock(state_mutex_);
        motors_id.clear();
        mode_flag = 0;
    }
    while (t++ < max_delay)
    {
        motor_send_2_unlocked();
        rclcpp::sleep_for(std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::duration<double>(0.02)));
        std::lock_guard<std::mutex> state_lock(state_mutex_);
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
bool canport::send_get_motor_state_cmd()
{
    return send_motor_state_query(MODE_MOTOR_STATE);
}

/**
 * @brief 发送获取电机状态命令2
 * @details 向所有电机发送获取状态的命令（类型2）
 */
bool canport::send_get_motor_state_cmd2()
{
    return send_motor_state_query(MODE_MOTOR_STATE2);
}

bool canport::send_motor_state_query(const uint8_t mode)
{
    std::lock_guard<std::mutex> command_lock(command_mutex_);
    if (ser == nullptr)
    {
        return false;
    }
    // send_2 同步写入。查询不会改变已暂存的控制帧，即使查询发生在旧式逐电机设置调用之间。
    cdc_tr_message_s request{};
    request.head.s.head = 0xF7;
    request.head.s.cmd = mode;
    request.head.s.len = 1;
    request.data.data[0] = 0x7F;
    return ser->send_2(&request);
}

/**
 * @brief 发送获取电机版本命令
 * @details 向所有电机发送获取版本的命令
 */
void canport::send_get_motor_version_cmd()
{
    std::lock_guard<std::mutex> command_lock(command_mutex_);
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
    motor_send_2_unlocked();
}

/**
 * @brief 设置功能版本
 * @param v 功能版本
 * @details 向CAN端口发送设置功能版本的命令，并等待响应
 */
void canport::set_fun_v(fun_version v)
{
    std::lock_guard<std::mutex> command_lock(command_mutex_);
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
        if (!motor_send_2_unlocked())
        {
            break;
        }
        rclcpp::sleep_for(std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::duration<double>(0.02)));
        std::lock_guard<std::mutex> state_lock(state_mutex_);
        if (v == fun_v)
        {
            // 保留的代码示例（当前未启用）：
            // RCLCPP_INFO(rclcpp::get_logger("livelybot_serial"), "\033[1;32m ttt %d\033[0m", t);
            break;
        }
    }

    // 检查是否成功设置功能版本
    if (t == MAX_DALAY)
    {
        RCLCPP_ERROR(rclcpp::get_logger("livelybot_serial"), "CANboard(%d) CANport(%d) fun_v err!!!", canboard_id, canport_id);
    }
}

/**
 * @brief 设置数据复位
 * @details 重置CDC传输消息数据
 */
void canport::set_data_reset()
{
    std::lock_guard<std::mutex> command_lock(command_mutex_);
    memset(cdc_tr_message.data.data, 0xFF, CDC_TR_MESSAGE_DATA_LEN);
}

/**
 * @brief 设置超时时间
 * @param t_ms 超时时间（毫秒）
 * @details 向所有电机发送设置超时时间的命令
 */
void canport::set_time_out(int16_t t_ms)
{
    std::lock_guard<std::mutex> command_lock(command_mutex_);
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

    motor_send_2_unlocked();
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
bool canport::motor_send_2()
{
    std::lock_guard<std::mutex> lock(command_mutex_);
    return motor_send_2_unlocked();
}

bool canport::motor_send_2_unlocked(
    const std::chrono::milliseconds io_lock_timeout)
{
    if (ser == nullptr)
    {
        RCLCPP_ERROR(rclcpp::get_logger("livelybot_serial"), "CANboard(%d) CANport(%d) has no serial transport",
                  canboard_id, canport_id);
        return false;
    }
    return ser->send_2(&cdc_tr_message, io_lock_timeout);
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
    std::lock_guard<std::mutex> command_lock(command_mutex_);
    // 设置命令类型
    if (cdc_tr_message.head.s.cmd != MODE_BOOTLOADER)
    {
        cdc_tr_message.head.s.head = 0XF7;
        cdc_tr_message.head.s.cmd = MODE_BOOTLOADER;
        cdc_tr_message.head.s.len = 1;
        memset(&cdc_tr_message.data, 0, cdc_tr_message.head.s.len);
    }

    // 发送三次命令确保执行
    motor_send_2_unlocked();
    motor_send_2_unlocked();
    motor_send_2_unlocked();
}

/**
 * @brief CAN板FDCAN复位
 * @details 向CAN板发送FDCAN复位命令，发送三次确保执行
 */
void canport::canboard_fdcan_reset()
{
    std::lock_guard<std::mutex> command_lock(command_mutex_);
    // 设置命令类型
    if (cdc_tr_message.head.s.cmd != MODE_FDCAN_RESET)
    {
        cdc_tr_message.head.s.head = 0XF7;
        cdc_tr_message.head.s.cmd = MODE_FDCAN_RESET;
        cdc_tr_message.head.s.len = 1;
        memset(&cdc_tr_message.data, 0, cdc_tr_message.head.s.len);
    }

    // 发送三次命令确保执行
    motor_send_2_unlocked();
    motor_send_2_unlocked();
    motor_send_2_unlocked();
}

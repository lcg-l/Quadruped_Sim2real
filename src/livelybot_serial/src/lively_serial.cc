#include "livelybot_serial/lively_serial.h"

#include <algorithm>
#include <cerrno>
#include <cstdint>
#include <cstring>
#include <fcntl.h>
#include <poll.h>
#include <sys/ioctl.h>
#include <thread>
#include <unistd.h>


lively_serial::lively_serial(std::string *port, uint32_t baudrate)
{
    init_flag.store(false);
    error_flag.store(false);
    p_port_version = nullptr;
    p_motor_id = nullptr;
    p_mode_flag = nullptr;
    p_fun_v = nullptr;
    p_state_mutex = nullptr;

    if (port == nullptr || port->empty())
    {
        RCLCPP_ERROR(rclcpp::get_logger("livelybot_serial"), "Cannot initialize serial transport with an empty port");
        error_flag.store(true);
        return;
    }

    port_name_ = *port;
    try
    {
        _ser.setPort(port_name_); // 设置打开的串口名称
        _ser.setBaudrate(baudrate);
        // 限制接收唤醒和写入等待时间，使停止路径可以报告失败并重试，而不是无限等待排空。Livelybot CDC-ACM 板打开复合接口后可能需数百毫秒才能接受首帧，因此沿用厂商 SDK 的超时值；100 ms 会导致 write() 只返回 0/8 字节并误锁存传输故障。
        serial::Timeout to = serial::Timeout::simpleTimeout(1000); // 创建timeout
        _ser.setTimeout(to);                                      // 设置串口的timeout

        // 打开串口
        _ser.open(); // 打开串口
    }
    catch (const std::exception &e)
    {
        RCLCPP_ERROR_STREAM(rclcpp::get_logger("livelybot_serial"), "Motor unable to open port " << port_name_ << ": " << e.what());
        this->error_flag.store(true);
    }
    if (!error_flag.load() && _ser.isOpen())
    {
        // RCLCPP_INFO_STREAM(rclcpp::get_logger("livelybot_serial"), "Motor Serial Port initialized."); // 成功打开串口，打印信息
        init_flag.store(true);
    }
}


lively_serial::~lively_serial()
{
    init_flag.store(false);
    close();
}

void lively_serial::recv_1for6_42()
{
    uint16_t CRC16 = 0;
    cdc_tr_message_data_s cdc_rx_message_data = {0};
    while (rclcpp::ok() && init_flag.load())
    {
        cdc_tr_message_head_data_s SOF{};
        try
        {
            // CDC-ACM 为全双工，因此封装层对读写分别加锁。close() 先清除 init_flag，再获取两把锁。
            std::lock_guard<std::timed_mutex> read_lock(read_mutex_);
            if (!init_flag.load() || !_ser.isOpen())
            {
                break;
            }
            if (_ser.read(&(SOF.head), 1) != 1)
            {
                continue;
            }
            if (SOF.head == 0xF7)      // 帧头。
            {
                if (_ser.read(&(SOF.cmd), 4) != 4)
                {
                    error_flag.store(true);
                    init_flag.store(false);
                    break;
                }
                if (SOF.crc8 == Get_CRC8_Check_Sum((uint8_t *)&(SOF.cmd), 3, 0xFF)) // 命令编号 cmd_id。
                {
                    if (SOF.len > CDC_TR_MESSAGE_DATA_LEN)
                    {
                        RCLCPP_ERROR(rclcpp::get_logger("livelybot_serial"), "Serial frame length %u exceeds %u-byte payload; stopping receiver",
                                  static_cast<unsigned int>(SOF.len),
                                  static_cast<unsigned int>(CDC_TR_MESSAGE_DATA_LEN));
                        error_flag.store(true);
                        init_flag.store(false);
                        break;
                    }
                    if (_ser.read((uint8_t *)&CRC16, 2) != 2 ||
                        _ser.read((uint8_t *)&cdc_rx_message_data, SOF.len) != SOF.len)
                    {
                        error_flag.store(true);
                        init_flag.store(false);
                        break;
                    }
                    if (CRC16 != crc_ccitt(0xFFFF, (const uint8_t *)&cdc_rx_message_data, SOF.len))
                    {
                        // CRC 失败时清空整个固定大小接收联合体；原 sizeof/sizeof(int) 表达式只清除了缓冲区前四分之一。
                        memset(&cdc_rx_message_data, 0, sizeof(cdc_rx_message_data));
                    }
                    else
                    {
                        // 保留的代码示例（当前未启用）：
                        // printf("cmd %02X  ", SOF.cmd);
                        // for (int i = 0; i < SOF.len; i++)
                        // {
                        //     printf("0x%02X ", cdc_rx_message_data.data[i]);
                        // }
                        // printf("\n");

                        switch (SOF.cmd)
                        {
                        case (MODE_RESET_ZERO):
                        case (MODE_CONF_WRITE):
                            if (p_mode_flag != nullptr && p_motor_id != nullptr)
                            {
                                std::unique_lock<std::mutex> state_lock;
                                if (p_state_mutex != nullptr)
                                {
                                    state_lock = std::unique_lock<std::mutex>(*p_state_mutex);
                                }
                                *p_mode_flag = SOF.cmd;
                                for (int i = 0; i < SOF.len; i++)
                                {
                                    p_motor_id->insert(cdc_rx_message_data.data[i]);
                                }
                            }
                            break;

                        case(MODE_SET_NUM):
                            if (SOF.len >= 4 && p_port_version != nullptr)
                            {
                                std::unique_lock<std::mutex> state_lock;
                                if (p_state_mutex != nullptr)
                                {
                                    state_lock = std::unique_lock<std::mutex>(*p_state_mutex);
                                }
                                *p_port_version = cdc_rx_message_data.data[2];
                                *p_port_version += (float)cdc_rx_message_data.data[3] * 0.1f;
                            }
                            break;
                        case(MODE_FUN_V):
                            if (SOF.len >= 1 && p_fun_v != nullptr)
                            {
                                std::unique_lock<std::mutex> state_lock;
                                if (p_state_mutex != nullptr)
                                {
                                    state_lock = std::unique_lock<std::mutex>(*p_state_mutex);
                                }
                                *p_fun_v = (fun_version)cdc_rx_message_data.data[0];
                            }
                            break;
                        case(MODE_MOTOR_VERSION):
                            for (size_t i = 0; i < SOF.len / sizeof(cdc_rx_motor_version_s); i++)
                            {
                                motor *target = nullptr;
                                {
                                    std::lock_guard<std::mutex> map_lock(map_mutex_);
                                    auto it = Map_Motors_p.find(cdc_rx_message_data.motor_version[i].id);
                                    if (it != Map_Motors_p.end())
                                    {
                                        target = it->second;
                                    }
                                }
                                if (target != nullptr)
                                {
                                    target->set_version(cdc_rx_message_data.motor_version[i]);
                                }
                            }
                            break;

                        case(MODE_MOTOR_STATE):
                            for (size_t i = 0; i < SOF.len / sizeof(cdc_rx_motor_state_s); i++)
                            {
                                motor *target = nullptr;
                                {
                                    std::lock_guard<std::mutex> map_lock(map_mutex_);
                                    auto it = Map_Motors_p.find(cdc_rx_message_data.motor_state[i].id);
                                    if (it != Map_Motors_p.end())
                                    {
                                        target = it->second;
                                    }
                                }
                                if (target != nullptr)
                                {
                                    target->fresh_data(0, 0,
                                                    cdc_rx_message_data.motor_state[i].pos,
                                                    cdc_rx_message_data.motor_state[i].val,
                                                    cdc_rx_message_data.motor_state[i].tqe);
                                }
                            }
                            break;
                        case(MODE_MOTOR_STATE2):
                            for (size_t i = 0; i < SOF.len / sizeof(cdc_rx_motor_state2_s); i++)
                            {
                                motor *target = nullptr;
                                {
                                    std::lock_guard<std::mutex> map_lock(map_mutex_);
                                    auto it = Map_Motors_p.find(cdc_rx_message_data.motor_state2[i].id);
                                    if (it != Map_Motors_p.end())
                                    {
                                        target = it->second;
                                    }
                                }
                                if (target != nullptr)
                                {
                                    target->fresh_data(
                                                    cdc_rx_message_data.motor_state2[i].mode,
                                                    cdc_rx_message_data.motor_state2[i].fault,
                                                    cdc_rx_message_data.motor_state2[i].pos,
                                                    cdc_rx_message_data.motor_state2[i].val,
                                                    cdc_rx_message_data.motor_state2[i].tqe);
                                }
                            }
                            break;
                        }
                    }
                }
                else
                {
                    // 保留的代码示例（当前未启用）：
                    // RCLCPP_ERROR(rclcpp::get_logger("livelybot_serial"), "clcl");
                }
            }
        }
        catch(const std::exception& e)
        {
            RCLCPP_ERROR_THROTTLE(rclcpp::get_logger("livelybot_serial"), quadruped_common::steady_clock(), 1000, "Serial receive failed on %s: %s",
                               port_name_.c_str(), e.what());
            init_flag.store(false);
            error_flag.store(true);
            break;
        }
    }
}

bool lively_serial::is_serial_error(void) const
{
    return this->error_flag.load();
}

void lively_serial::set_run_flag(bool flag)
{
    if (!flag)
    {
        this->init_flag.store(false);
        return;
    }

    // 不能只切换接收标志就重新启用已关闭或故障的传输。重连必须在旧拓扑释放后创建全新传输对象。
    std::lock_guard<std::timed_mutex> write_lock(write_mutex_);
    this->init_flag.store(!error_flag.load() && _ser.isOpen());
}

bool lively_serial::get_run_flag(void)
{
    return this->init_flag.load();
}

void lively_serial::close(void)
{
    init_flag.store(false);
    std::scoped_lock<std::timed_mutex, std::timed_mutex> io_locks(
        read_mutex_, write_mutex_);
    try
    {
        if(_ser.isOpen())
        {
            // 此处不要调用 serial::Serial::flush()，它使用无时间上限的 tcdrain()；关闭必须是有时间界限的生命周期操作。
            _ser.close();
        }
    }
    catch(const std::exception& e)
    {
        RCLCPP_ERROR_THROTTLE(rclcpp::get_logger("livelybot_serial"), quadruped_common::steady_clock(), 1000, "Serial close failed on %s: %s",
                           port_name_.c_str(), e.what());
        error_flag.store(true);
    }
}

bool lively_serial::send_2(
    cdc_tr_message_s *cdc_tr_message,
    const std::chrono::milliseconds io_lock_timeout)
{
    if (cdc_tr_message == nullptr)
    {
        RCLCPP_ERROR(rclcpp::get_logger("livelybot_serial"), "Cannot send a null CDC motor command");
        error_flag.store(true);
        return false;
    }

    if (cdc_tr_message->head.s.len > CDC_TR_MESSAGE_DATA_LEN)
    {
        RCLCPP_ERROR(rclcpp::get_logger("livelybot_serial"), "Cannot send CDC frame with payload length %u (maximum %u)",
                  static_cast<unsigned int>(cdc_tr_message->head.s.len),
                  static_cast<unsigned int>(CDC_TR_MESSAGE_DATA_LEN));
        error_flag.store(true);
        return false;
    }

    if (io_lock_timeout.count() <= 0)
    {
        RCLCPP_ERROR(rclcpp::get_logger("livelybot_serial"), "Serial I/O lock timeout must be positive");
        return false;
    }

    std::unique_lock<std::timed_mutex> write_lock(write_mutex_, std::defer_lock);
    if (io_lock_timeout == std::chrono::milliseconds::max())
    {
        write_lock.lock();
    }
    else if (!write_lock.try_lock_for(io_lock_timeout))
    {
        RCLCPP_ERROR_THROTTLE(rclcpp::get_logger("livelybot_serial"), quadruped_common::steady_clock(), 1000,
                           "Timed out waiting for serial I/O lock on %s",
                           port_name_.c_str());
        return false;
    }
    if (!_ser.isOpen() || !init_flag.load())
    {
        RCLCPP_ERROR_THROTTLE(rclcpp::get_logger("livelybot_serial"), quadruped_common::steady_clock(), 1000, "Cannot send CDC motor command: serial port is closed");
        error_flag.store(true);
        init_flag.store(false);
        return false;
    }

    cdc_tr_message->head.s.crc8 = Get_CRC8_Check_Sum(&(cdc_tr_message->head.data[1]), 3, 0xFF);
    cdc_tr_message->head.s.crc16 = crc_ccitt(0xFFFF, &(cdc_tr_message->data.data[0]), cdc_tr_message->head.s.len);

    // 保留的代码示例（当前未启用）：
    // uint8_t *byte_ptr = (uint8_t *)&cdc_tr_message->head.s.head;
    // printf("send:\n");
    // for (size_t i = 0; i < cdc_tr_message->head.s.len + 7; i++)
    // {
    //     printf("0x%.2X ", byte_ptr[i]);
    // }
    // printf("\n\n");

    try
    {
        const size_t frame_len = cdc_tr_message->head.s.len + sizeof(cdc_tr_message_head_s);
        const size_t bytes_written = _ser.write(
            (const uint8_t *)&cdc_tr_message->head.s.head, frame_len);
        if (bytes_written != frame_len)
        {
            RCLCPP_ERROR(rclcpp::get_logger("livelybot_serial"), "Short CDC frame write: %zu/%zu bytes", bytes_written, frame_len);
            error_flag.store(true);
            init_flag.store(false);
            return false;
        }
        return true;
    }
    catch(const std::exception& e)
    {
        RCLCPP_ERROR_THROTTLE(rclcpp::get_logger("livelybot_serial"), quadruped_common::steady_clock(), 1000, "Serial send failed on %s: %s",
                           port_name_.c_str(), e.what());
        init_flag.store(false);
        error_flag.store(true);
        return false;
    }

    return false;
}


bool lively_serial::flush_output(const std::chrono::milliseconds timeout)
{
    if (timeout.count() <= 0)
    {
        RCLCPP_ERROR(rclcpp::get_logger("livelybot_serial"), "Serial output flush timeout must be positive");
        return false;
    }

    std::unique_lock<std::timed_mutex> write_lock(write_mutex_, std::defer_lock);
    if (!write_lock.try_lock_for(timeout))
    {
        RCLCPP_ERROR_THROTTLE(rclcpp::get_logger("livelybot_serial"), quadruped_common::steady_clock(), 1000,
                           "Timed out waiting for serial I/O lock while draining %s",
                           port_name_.c_str());
        return false;
    }
    if (!_ser.isOpen() || !init_flag.load())
    {
        RCLCPP_ERROR_THROTTLE(rclcpp::get_logger("livelybot_serial"), quadruped_common::steady_clock(), 1000, "Cannot drain serial output: serial port is closed");
        error_flag.store(true);
        init_flag.store(false);
        return false;
    }

#if defined(__linux__) && defined(TIOCOUTQ)
    // serial::Serial 不公开文件描述符，因此单独打开非阻塞观察描述符用于 TIOCOUTQ，且不读写任何字节。轮询输出队列可避免串口库无限等待的 tcdrain()。
    const int observer_fd = ::open(port_name_.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);
    if (observer_fd < 0)
    {
        RCLCPP_ERROR_THROTTLE(rclcpp::get_logger("livelybot_serial"), quadruped_common::steady_clock(), 1000, "Cannot observe serial output queue for %s: %s",
                           port_name_.c_str(), std::strerror(errno));
        error_flag.store(true);
        return false;
    }

    const std::chrono::steady_clock::time_point deadline =
        std::chrono::steady_clock::now() + timeout;
    bool drained = false;
    while (std::chrono::steady_clock::now() < deadline)
    {
        int pending = 0;
        if (::ioctl(observer_fd, TIOCOUTQ, &pending) != 0)
        {
            RCLCPP_ERROR_THROTTLE(rclcpp::get_logger("livelybot_serial"), quadruped_common::steady_clock(), 1000, "Cannot inspect serial output queue for %s: %s",
                               port_name_.c_str(), std::strerror(errno));
            break;
        }
        if (pending == 0)
        {
            drained = true;
            break;
        }

        const auto remaining = std::chrono::duration_cast<std::chrono::milliseconds>(
            deadline - std::chrono::steady_clock::now());
        const int wait_ms = static_cast<int>(std::max<int64_t>(
            1, std::min<int64_t>(2, remaining.count())));
        struct pollfd poll_descriptor;
        poll_descriptor.fd = observer_fd;
        poll_descriptor.events = POLLOUT;
        poll_descriptor.revents = 0;
        const int poll_result = ::poll(&poll_descriptor, 1, wait_ms);
        if (poll_result < 0 && errno != EINTR)
        {
            RCLCPP_ERROR_THROTTLE(rclcpp::get_logger("livelybot_serial"), quadruped_common::steady_clock(), 1000, "Cannot poll serial output queue for %s: %s",
                               port_name_.c_str(), std::strerror(errno));
            break;
        }
    }

    ::close(observer_fd);
    if (!drained)
    {
        RCLCPP_ERROR_THROTTLE(rclcpp::get_logger("livelybot_serial"), quadruped_common::steady_clock(), 1000, "Serial output queue did not drain within %ld ms on %s",
                           static_cast<long>(timeout.count()), port_name_.c_str());
    }
    return drained;
#else
    (void)timeout;
    RCLCPP_ERROR(rclcpp::get_logger("livelybot_serial"), "Bounded serial output flush is unsupported on this platform");
    return false;
#endif
}

bool lively_serial::is_ready() const
{
    std::lock_guard<std::timed_mutex> write_lock(write_mutex_);
    return init_flag.load() && _ser.isOpen();
}


void lively_serial::port_version_init(float *p)
{
    p_port_version = p;
}


void lively_serial::port_motors_id_init(std::unordered_set<int> *_p_motor_id, int *_p_mode_flag)
{
    p_motor_id = _p_motor_id;
    p_mode_flag = _p_mode_flag;
}

void lively_serial::port_state_mutex_init(std::mutex *_p_state_mutex)
{
    p_state_mutex = _p_state_mutex;
}


void lively_serial::init_map_motor(std::map<int, motor *> *_Map_Motors_p)
{
    std::lock_guard<std::mutex> lock(map_mutex_);
    Map_Motors_p.clear();
    if (_Map_Motors_p != nullptr)
    {
        Map_Motors_p = *_Map_Motors_p;
    }
}


void lively_serial::port_fun_v_init(fun_version *_p_fun_v)
{
    p_fun_v = _p_fun_v;
}

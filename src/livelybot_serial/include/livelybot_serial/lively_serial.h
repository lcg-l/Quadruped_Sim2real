#ifndef _LIVELY_SERIAL_H_
#define _LIVELY_SERIAL_H_

#include "livelybot_serial/serial_struct.h"
#include "serial/serial.h"
#include <quadruped_common/parameters.h>
#include "livelybot_serial/hardware/motor.h"

#include <atomic>
#include <chrono>
#include <map>
#include <mutex>
#include <string>
#include <unordered_set>

class lively_serial
{
private:
    serial::Serial _ser;
    std::atomic<bool> init_flag;
    std::string port_name_;
    // 串口传输为全双工。读写分别加锁，避免持续读取反馈的线程阻塞安全命令。close() 先清除 init_flag，再获取两把锁。
    mutable std::timed_mutex read_mutex_;
    mutable std::timed_mutex write_mutex_;
    mutable std::mutex map_mutex_;
    std::map<int, motor *> Map_Motors_p;

    float *p_port_version = NULL;
    std::unordered_set<int> *p_motor_id = NULL;
    int *p_mode_flag = NULL;
    fun_version *p_fun_v = NULL;
    std::mutex *p_state_mutex = nullptr;

public:
    lively_serial(std::string *port, uint32_t baudrate);
    ~lively_serial();

    std::atomic<bool> error_flag;
    // 仅当串口传输接受了完整帧时返回 true。此路径不进行动态内存分配。
    bool send_2(
        cdc_tr_message_s *cdc_tr_message,
        std::chrono::milliseconds io_lock_timeout =
            std::chrono::milliseconds::max());
    // 等待 UART 输出队列清空，但不超过 timeout。避免调用 serial::Serial::flush()，因为附带串口库将其映射为无时间上限的 tcdrain()。
    bool flush_output(std::chrono::milliseconds timeout =
                          std::chrono::milliseconds(100));
    bool is_ready() const;
    uint16_t return_data_len(uint8_t cmd_id);
    void recv_1for6_42();
    void port_version_init(float *p);
    void port_motors_id_init(std::unordered_set<int> *_p_motor_id, int *_p_mode_flag);
    void port_state_mutex_init(std::mutex *_p_state_mutex);
    void init_map_motor(std::map<int, motor *> *_Map_Motors_p);
    void port_fun_v_init(fun_version *_p_fun_v);
    lively_serial(const lively_serial &) = delete;
    lively_serial &operator=(const lively_serial &) = delete;
    bool is_serial_error(void) const;
    void set_run_flag(bool flag);
    bool get_run_flag(void);
    void close(void);
};

#endif

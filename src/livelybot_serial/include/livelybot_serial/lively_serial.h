#ifndef _LIVELY_SERIAL_H_
#define _LIVELY_SERIAL_H_

#include "serial_struct.h"
#include "serial/serial.h"
#include "ros/ros.h"
#ifndef RELEASE
#include "motor.h"
#else
#include "hardware/motor.h"
#endif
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
    // Serial transport is full duplex. Keep reads and writes independent so
    // a continuously running feedback reader cannot starve a safety command.
    // close() acquires both locks after clearing init_flag.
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
    // Returns true only when the complete frame was accepted by the serial
    // transport.  No dynamic allocation is performed by this path.
    bool send_2(
        cdc_tr_message_s *cdc_tr_message,
        std::chrono::milliseconds io_lock_timeout =
            std::chrono::milliseconds::max());
    // Wait for the UART output queue to become empty, but never longer than
    // timeout.  This intentionally avoids serial::Serial::flush(), which
    // maps to an unbounded tcdrain() in the bundled serial library.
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

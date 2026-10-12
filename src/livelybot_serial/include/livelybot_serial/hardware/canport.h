#ifndef _CANPORT_H_
#define _CANPORT_H_
#include <quadruped_common/parameters.h>
#include "livelybot_serial/hardware/motor.h"
#include "livelybot_serial/hardware/stop_command.h"
#include <condition_variable>
#include <chrono>
#include <mutex>
#include <thread>
#include "../lively_serial.h"
#include <unordered_set>
#include <iostream>


#define  PORT_MOTOR_NUM_MAX  30

class canport
{
private:
    int motor_num = 0;
    rclcpp::Node::SharedPtr n;
    std::vector<motor *> Motors;
    std::map<int, motor *> Map_Motors_p;
    int canboard_id = 0, canport_id = 0;
    lively_serial *ser = nullptr;
    cdc_tr_message_s cdc_tr_message{};
    std::mutex command_mutex_;
    int id_max = 0;
    float port_version = 0.0f;
    fun_version fun_v = fun_v1;
    std::unordered_set<int> motors_id;
    int mode_flag = 0;
    std::vector<int> port_motor_id;
    mutable std::mutex state_mutex_;
    bool valid_ = false;
    std::string error_message_;

    bool motor_send_2_unlocked(
        std::chrono::milliseconds io_lock_timeout =
            std::chrono::milliseconds::max());
    bool send_motor_state_query(uint8_t mode);

public:
    canport(const rclcpp::Node::SharedPtr& node, int _CANport_num, int _CANboard_num, lively_serial *_ser);
    ~canport();
    canport(const canport&) = delete;
    canport& operator=(const canport&) = delete;
    bool is_valid() const;
    std::string error_message() const;

    float set_motor_num();
    int set_reset_zero();
    int set_reset_zero(int id);
    bool set_stop(std::chrono::milliseconds io_lock_timeout =
                      std::chrono::milliseconds::max());
    void set_motor_runzero();
    void set_reset();
    void set_reset(int id);
    void set_conf_write();
    int set_conf_write(int id);
    bool send_get_motor_state_cmd();
    bool send_get_motor_state_cmd2();
    void send_get_motor_version_cmd();
    void set_fun_v(fun_version v);
    void set_data_reset();
    void set_time_out(int16_t t_ms);
    void puch_motor(std::vector<motor *> *_Motors);
    bool motor_send_2();
    int get_motor_num();
    int get_canboard_id();
    int get_canport_id();
    void canboard_bootloader();
    void canboard_fdcan_reset();
};

#endif

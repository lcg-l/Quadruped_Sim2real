#ifndef _MOTOR_H_
#define _MOTOR_H_

/*
 * 电机类：定义电机类型、控制参数和状态管理。
 * 支持多种电机型号，包括位置、速度、力矩控制模式。
 * 包含电机力矩修正系数和位置速度转换类型。
 */

#include "../serial_struct.h"
#include <stdint.h>
#include <atomic>
#include <cstdint>
#include <mutex>
#include <unordered_map>
#include <quadruped_common/parameters.h>
#include "livelybot_msg/msg/motor_state.hpp"


#define my_2pi (6.28318530717f)  // 2π 常量
#define my_pi (3.14159265358f)   // π 常量

#define MEM_INDEX_ID(id) ((id) - 1)  // 电机 ID 内存索引宏


// 电机类型枚举：定义支持的电机型号
enum motor_type  // 注释掉的暂无力矩修正系数
{
    null = 0,
    m3536_32,
    m4538_19,
    m5046_20,
    m5047_09,
    // m5047_19,
    // m5047_20,
    // m5047_30,
    m5047_36,
    m4530_30,
    m5036_30,
    // m4438_08,
    // m4438_16,
    m4438_30,
    m4438_32,
    // m7136_07,
    // m7233_08,
    // m6056_08,
    m6056_36,
    // m3536_32,
    m5043_20,
    // m5043_35,
    m7256_35,
    // m6057_36,
    m60sg_35,
    m60bm_35,

    m5047_36_2,

    mGeneral,  // 力矩已在电机内部修正
};

// 电机类型字符串映射：用于配置文件解析
const std::unordered_map<std::string, motor_type> motor_type2 =  // 注释掉的暂无力矩修正系数
{
    {"NULL", motor_type::null},
    {"3536_32", motor_type::m3536_32},
    {"4538_19", motor_type::m4538_19},
    {"5046_20", motor_type::m5046_20},
    {"5047_9", motor_type::m5047_09},
    // 保留的代码示例（当前未启用）：
    // {"5047_19", motor_type::m5047_19},
    // {"5047_20", motor_type::m5047_20},
    // {"5047_30", motor_type::m5047_30},
    {"5047_36", motor_type::m5047_36},    // 老款5047_36力矩系数，
    {"4530_30", motor_type::m4530_30},
    {"4530", motor_type::m4530_30},
    {"5036_30", motor_type::m5036_30},
    {"5036", motor_type::m5036_30},
    // Legacy 4438 configuration name. The 4530 hardware profile is
    // wire-compatible with this SDK motor model until model reporting exists.
    {"4438_30", motor_type::m4530_30},
    {"4438", motor_type::m4530_30},
    // {"4438_8", motor_type::m4438_08},
    // {"4438_16", motor_type::m4438_16},
    // Keep the old enum below for source compatibility, but parse the legacy
    // wire/configuration name as the new 4530 model above.
    {"4438_32", motor_type::m4438_32},
    // 保留的代码示例（当前未启用）：
    // {"7136_7", motor_type::m7136_07},
    // {"7233_8", motor_type::m7233_08},
    // {"6056_8", motor_type::m6056_08},
    {"6056_36", motor_type::m6056_36},
    // 保留的代码示例（当前未启用）：
    // {"3536_32", motor_type::m3536_32},
    {"5043_20", motor_type::m5043_20},
    // 保留的代码示例（当前未启用）：
    // {"5043_35", motor_type::m5043_35},
    {"7256_35", motor_type::m7256_35},
    // 保留的代码示例（当前未启用）：
    // {"6057_36", motor_type::m6057_36},
    {"60SG_35", motor_type::m60sg_35},
    {"60BM_35", motor_type::m60bm_35},
    {"5047_36_2", motor_type::m5047_36_2},  // 新版5047_36（目前的电机都是新款）的力矩系数，建议新算法的5047_36电机都采用此系数
    {"General", motor_type::mGeneral},  // 力矩已在电机内部修正
};

// 电机力矩调整系数映射：不同电机型号的力矩修正系数
const std::unordered_map<motor_type, float> motor_tqe_adj =
{
    {motor_type::m3536_32,   0.4581f},
    {motor_type::m5046_20,   0.5280f},
    {motor_type::m4538_19,   0.4450f},
    {motor_type::m5047_09,   0.5330f},
    {motor_type::m5047_36,   0.4938f},
    {motor_type::m4530_30,   0.5256f},
    {motor_type::m5036_30,   0.5256f},
    {motor_type::m5047_36_2, 0.8030f},
    {motor_type::m4438_32,   0.5584f},
    {motor_type::m6056_36,   0.6770f},
    {motor_type::m7256_35,   0.6770f},
    {motor_type::m60sg_35,   0.7942f},
    {motor_type::m60bm_35,   0.7942f},
    {motor_type::m5043_20,   0.9660f},
    {motor_type::mGeneral,   0.5000f}
};

// 位置速度转换类型枚举：定义位置和速度的单位转换类型
enum pos_vel_convert_type
{
    radian_2pi = 0,  // 弧度制
    angle_360,       // 角度制
    turns,           // 圈数
};

extern const std::unordered_map<std::string, motor_type> motor_type2;


class motor
{
private:
    int type = 0, id = 0, num = 0, CANport_num = 0, CANboard_num = 0;
    rclcpp::Node::SharedPtr n;
    motor_back_t data;
    rclcpp::Publisher<livelybot_msg::msg::MotorState>::SharedPtr _motor_pub;
    livelybot_msg::msg::MotorState p_msg;
    mutable std::mutex state_mutex_;
    // 仅供主机使用的元数据，不得修改紧凑排列的通信结构体。
    std::uint64_t receive_sequence_ = 0U;
    double received_monotonic_seconds_ = 0.0;
    std::string motor_name;
    std::atomic<motor_type> type_{motor_type::null};
    cdc_tr_message_s *p_cdc_tx_message = NULL;
    // 同一 CAN 端口上的所有电机共享此锁；电机填充自己的命令槽位或端口序列化帧时，用它保护端口命令缓冲区。
    std::mutex *p_command_mutex = nullptr;
    int id_max = 0;
    int control_type = 0;
    pos_vel_convert_type pos_vel_type = radian_2pi;
    bool pos_limit_enable = false;
    float pos_upper = 0.0f;
    float pos_lower = 0.0f;
    bool tor_limit_enable = false;
    float tor_upper = 0.0f;
    float tor_lower = 0.0f;
    cdc_rx_motor_version_s version{};
    std::atomic<bool> valid_{true};
    std::string error_message_;

public:
    motor_pos_val_tqe_rpd_s cmd_int16_5param;
    // 原子限位标志包含在机器人反馈快照中。
    std::atomic<int> pos_limit_flag{0}; // 0 正常，1 上限，-1 下限
    std::atomic<int> tor_limit_flag{0}; // 0 正常，1 上限，-1 下限
    motor(const rclcpp::Node::SharedPtr& node, int _motor_num, int _CANport_num, int _CANboard_num,
          cdc_tr_message_s *_p_cdc_tx_message, int _id_max,
          std::mutex *_p_command_mutex = nullptr);
    ~motor() {}
    bool is_valid() const;
    std::string error_message() const;

    inline int16_t pos_float2int(float in_data, uint8_t type);
    inline int16_t vel_float2int(float in_data, uint8_t type);
    inline int16_t tqe_float2int(float in_data, motor_type motor_type);
    inline float pos_int2float(int16_t in_data, uint8_t type);
    inline float vel_int2float(int16_t in_data, uint8_t type);
    inline float tqe_int2float(int16_t in_data, motor_type type);
    inline float pid_scale(float in_data, motor_type motor_type);
    inline int16_t kp_float2int(float in_data, uint8_t type, motor_type motor_type);
    inline int16_t ki_float2int(float in_data, uint8_t type, motor_type motor_type);
    inline int16_t kd_float2int(float in_data, uint8_t type, motor_type motor_type);
    inline int16_t int16_limit(int32_t data);


    void fresh_cmd_int16(float position, float velocity, float torque, float kp, float ki, float kd, float acc, float voltage, float current);

    void position(float position);
    void velocity(float velocity);
    void torque(float torque);
    void voltage(float voltage);
    void current(float current);
    void set_motorout(int16_t t_ms);
    void pos_vel_MAXtqe(float position, float velocity, float torque_max);
    void pos_vel_tqe_kp_kd(float position, float velocity, float torque, float Kp, float Kd);
    void pos_vel_tqe_kp_kd2(float position, float velocity, float torque, float kp, float kd);
    void pos_vel_kp_kd(float position, float velocity, float Kp, float Kd);
    void pos_vel_acc(float position, float velocity, float acc);
    void pos_vel_kp_ki_kd(float position, float velocity, float torque, float kp, float ki, float kd);

    void stop();
    void brake();
    void reset();
    void send_state_cmd();

    void fresh_data(uint8_t mode, uint8_t fault, int16_t position, int16_t velocity, int16_t torque);
    // 线程安全的值拷贝接口。返回对象独立于电机生命周期，调用者可在重连期间保留它。
    motor_back_t get_feedback_snapshot(
        std::uint64_t* receive_sequence = nullptr,
        double* received_monotonic_seconds = nullptr) const;
    cdc_rx_motor_version_s get_version_snapshot() const;

    int get_motor_id();
    int get_motor_type();
    motor_type get_motor_enum_type();
    int get_motor_num();
    void set_motor_type(size_t type);
    void set_motor_type(motor_type type);
    int get_motor_belong_canport();
    int get_motor_belong_canboard();
    motor_pos_val_tqe_rpd_s *return_pos_val_tqe_rpd_p();
    size_t return_size_motor_pos_val_tqe_rpd_s();
    std::string get_motor_name();
    void set_version(cdc_rx_motor_version_s &v);
    void print_version();
    void set_type(motor_type t);
};
#endif

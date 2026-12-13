#include <quadruped_common/parameters.h>
#include <quadruped_common/parameters.h>
#include <cstdint>
#include <serial/serial.h>
#include <boost/circular_buffer.hpp>
#include <boost/shared_array.hpp>
#include <boost/thread/condition_variable.hpp>
#include <boost/thread.hpp>
#include <boost/thread/mutex.hpp>

#include <std_msgs/msg/int8.hpp>
#include <std_msgs/msg/u_int8.hpp>
#include <std_msgs/msg/u_int32.hpp>
#include <std_msgs/msg/empty.hpp>
#include <std_msgs/msg/string.hpp>

#include <sensor_msgs/msg/imu.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Matrix3x3.h>
#include <visualization_msgs/msg/marker.hpp>
#include <nav_msgs/msg/path.hpp>

// 保留的代码示例（当前未启用）：
// #include "yesense_imu/msg/yesense_imu_setting.hpp"
#include "yesense_imu/msg/yesense_imu_all_data.hpp"
#include "yesense_imu/msg/yesense_imu_status.hpp"
#include "yesense_imu/msg/yesense_imu_sensor_data.hpp"
#include "yesense_imu/msg/yesense_imu_cmd_resp.hpp"
#include "yesense_imu/msg/yesense_imu_velocity.hpp"

#include "analysis_data.h"
#include <iostream>

#define ENBALE_DEBUG_OUTPUT 1
#define ENABLE_SERIAL_INPUT 1

#define DATA_BUF_SIZE 1024

namespace yesense{

// IMU 数据协议。
/* 输出协议：帧头 1（0x59）+ 帧头 2（0x53）+ tid（2 字节）+ 负载长度（1 字节）+ 负载数据（N 字节）+ ck1（1 字节）+ ck2（1 字节）。
 * CRC 校验范围从 TID 开始，到负载数据最后一个字节为止。 */
const uint8_t MODE_HEADER1            = 0;
const uint8_t MODE_HEADER2            = 1;
const uint8_t MODE_TID_L              = 2;
const uint8_t MODE_TID_H              = 3;
const uint8_t MODE_LENGTH             = 4;
const uint8_t MODE_MESSAGE            = 5;
const uint8_t MODE_CHECKSUM_L         = 6;    // 消息和主题标识的校验值。
const uint8_t MODE_CHECKSUM_H         = 7;    // 消息和主题标识的校验值。

// GPS 原始数据模式。
const uint8_t MODE_GPS_RAW            = 10;

// IMU 参数协议。
/*--------------------------------------------------------------------------------------------------------------
* 输入协议为：header1(0x59) + header2(0x53) + class(1B) + id(3-bit) + len(13-bit) + message(Nbytes) + ck1(1B) + ck2(1B)
* crc校验从class开始到message的最后一个字节
*/
const uint8_t    PORDUCTION_INFO   = 0x00;
const uint8_t    RESET_ALL_PARAM   = 0x01;
const uint8_t    BAUDRATE          = 0x02;
const uint8_t    OUTPUT_FREEQUENCY = 0x03;
const uint8_t    OUTPUT_CONTENT    = 0x04;
const uint8_t    STANDARD_PARAM    = 0x05;
const uint8_t    MODE_SETTING      = 0x4D;
const uint8_t    NMEA_CONTENT      = 0x4E;



typedef enum _Id{
    QUERY_STATUS  = 0x00,
    CONFIG_MEMERY = 0x01,
    CONFIG_FLASH  = 0x02
}ID;


class YesenseDriver{
public:
    YesenseDriver(const rclcpp::Node::SharedPtr& nh);
    ~YesenseDriver();

    void run();
    void setParam();

    /**
     * @brief	发布当前有效数据包中的 IMU 与导航速度数据
     * @param[in]	imu_data 当前数据包解析后的传感器数据
     * @param[in]	velocity_valid 当前数据包是否包含导航速度字段
     * @return	none
     */
    void publish_imu(const protocol_info_t &imu_data, bool velocity_valid);
protected:
    void initSerial();
    void _spin();
    void spin();

    void update_position_by_gps(const protocol_info_t &imu_data, geometry_msgs::msg::PoseStamped &pose);

    // 产品信息相关0x00
    void onProductionInformationQuery(const std_msgs::msg::Int8::ConstSharedPtr& msg);

    //复位所有参数
    void onResetAllParam(const std_msgs::msg::UInt8::ConstSharedPtr& msg);

    // 波特率相关 0x02
    void onBaudrateQuery(const std_msgs::msg::Empty::ConstSharedPtr& msg);
    void onBaudrateSetting(const std_msgs::msg::UInt8::ConstSharedPtr& msg);

    // 频率相关 0x03
    void onFrequencyQuery(const std_msgs::msg::Empty::ConstSharedPtr& msg);
    void onFrequencySetting(const std_msgs::msg::UInt8::ConstSharedPtr& msg);

    // 输出内容相关 0x04
    void onOutputContentQuery(const std_msgs::msg::Empty::ConstSharedPtr& msg);
    void onOutputContentSetting(const std_msgs::msg::UInt8::ConstSharedPtr& msg);

    // 标准参数设置相关0x05
    void onStandardParamQuery(const std_msgs::msg::UInt8::ConstSharedPtr& msg);
    void onStandardParamSetting(const std_msgs::msg::UInt8::ConstSharedPtr& msg);

    // 模式设置相关0x4D
    void onModeSettingQuery(const std_msgs::msg::UInt8::ConstSharedPtr& msg);
    void onModeSettingSetting(const std_msgs::msg::UInt8::ConstSharedPtr& msg);

    // NMEA输出设置相关
    void onNmeaQuery(const std_msgs::msg::Empty::ConstSharedPtr& msg);
    void onNmeaSetting(const std_msgs::msg::UInt8::ConstSharedPtr& msg);

    // 保留的代码示例（当前未启用）：
    // void onExecYesenseCmd(const std_msgs::msg::String::ConstSharedPtr& msg);

    void on_gyro_bias_estimate(const std_msgs::msg::String::ConstSharedPtr& msg);

    int serial_pid_vid(const char *name);

private:
    std::string port_;                      //串口端口
	int baudrate_;                          //波特率
    serial::Serial serial_;                 //串口实例
    rclcpp::Node::SharedPtr nh_,nh_private_;

    rclcpp::Subscription<std_msgs::msg::Int8>::SharedPtr sub_product_info_;

    rclcpp::Subscription<std_msgs::msg::Empty>::SharedPtr sub_baudrate_request_;
    rclcpp::Subscription<std_msgs::msg::UInt8>::SharedPtr sub_baudrate_setting_;
    rclcpp::Subscription<std_msgs::msg::Empty>::SharedPtr sub_frequency_request_;
    rclcpp::Subscription<std_msgs::msg::UInt8>::SharedPtr sub_frequency_setting_;
    rclcpp::Subscription<std_msgs::msg::Empty>::SharedPtr sub_output_content_request_;
    rclcpp::Subscription<std_msgs::msg::UInt8>::SharedPtr sub_output_content_setting_;
    rclcpp::Subscription<std_msgs::msg::UInt8>::SharedPtr sub_standard_request_;
    rclcpp::Subscription<std_msgs::msg::UInt8>::SharedPtr sub_standard_setting_;
    rclcpp::Subscription<std_msgs::msg::UInt8>::SharedPtr sub_mode_request_;
    rclcpp::Subscription<std_msgs::msg::UInt8>::SharedPtr sub_mode_setting_;
    rclcpp::Subscription<std_msgs::msg::Empty>::SharedPtr sub_nmea_request_;
    rclcpp::Subscription<std_msgs::msg::UInt8>::SharedPtr sub_nmea_setting_;
    // 保留的代码示例（当前未启用）：


    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr sub_gyro_bias_estimate_;

    rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_pub_;
    rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr imu_pose_pub_;
    rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr imu_marker_pub_;
    rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr imu_path_pub_;
    rclcpp::Publisher<yesense_imu::msg::YesenseImuAllData>::SharedPtr imu_data_pub_;
    rclcpp::Publisher<yesense_imu::msg::YesenseImuAllData>::SharedPtr imu_all_data_pub_;
    rclcpp::Publisher<yesense_imu::msg::YesenseImuGpsData>::SharedPtr imu_gps_data_pub_;
    rclcpp::Publisher<yesense_imu::msg::YesenseImuGnssData>::SharedPtr imu_gnss_data_pub_;
    rclcpp::Publisher<yesense_imu::msg::YesenseImuStatus>::SharedPtr imu_status_pub_;
    rclcpp::Publisher<yesense_imu::msg::YesenseImuSensorData>::SharedPtr imu_sensor_data_pub_;
    rclcpp::Publisher<yesense_imu::msg::YesenseImuVelocity>::SharedPtr imu_velocity_pub_;
    rclcpp::Publisher<yesense_imu::msg::YesenseImuCmdResp>::SharedPtr pub_cmd_exec_resp_;

    sensor_msgs::msg::Imu g_imu_;
    std::string tf_parent_frame_id_;
	std::string tf_frame_id_;
	std::string frame_id_;
	double time_offset_in_seconds_;
	bool broadcast_tf_;
	double linear_acceleration_stddev_;
	double angular_velocity_stddev_;
	double orientation_stddev_;
    bool publish_auxiliary_topics_;


    // RingBuffer环形存储区，用于存储从串口中读出的数据
    std::string data_;
    boost::mutex m_mutex_;
    boost::condition_variable buffer_condition_;
    const int buffer_size_;
    boost::shared_ptr<boost::circular_buffer<char> > data_buffer_ptr_;
    std::uint64_t dropped_serial_bytes_;

    //检校码
    uint8_t ck1_;
    uint8_t ck2_;

    // spinOnce 使用的状态机变量。
    int mode_;
    int bytes_;
    int index_;
    int checksum_;

    std::atomic<bool> configured_;

    /* 用于时间同步。 */
    uint32_t last_sync_time;
    uint32_t last_sync_receive_time;
    uint32_t last_msg_timeout_time;

    uint8_t  message_in_[DATA_BUF_SIZE];
    uint8_t  gps_buf[DATA_BUF_SIZE];
    uint32_t gps_buf_index;
    std::map<uint32_t, std::string> gsp_raw;

    //查询参数返回值相关
    boost::mutex m_response_mutex_;
    bool wait_response_flag_;
    bool check_respose_flag_;
    int error_respose_cnt_;
    uint8_t length_low_;

    uint8_t param_class_;
    uint8_t param_id_;

    std::string param_prev_topic_id_;
    std::string param_prev_topic_cmd_;

    //数据处理线程
    boost::thread deseralize_thread_;
};

}

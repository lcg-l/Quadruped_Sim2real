#include "yesense_driver.h"
#include <map>
#include <vector>
#include <boost/algorithm/string.hpp>
#include <boost/algorithm/string/case_conv.hpp>
#include <libserialport.h>
#include <dirent.h>
#include <algorithm>
#include <cmath>

namespace yesense{

YesenseDriver::YesenseDriver(const rclcpp::Node::SharedPtr& nh)
    : nh_(nh)
    , nh_private_(nh)
    , port_("/dev/ttyS7")
    , baudrate_(460800)
    , publish_auxiliary_topics_(false)
    , buffer_size_(65536)
    , dropped_serial_bytes_(0U)
    , wait_response_flag_(false)
    , check_respose_flag_(false)
    , error_respose_cnt_(0)
    , mode_(0)
    , configured_(false)
{
    quadruped_common::param(nh_private_, "yesense_port",port_,port_);
    quadruped_common::param(nh_private_, "yesense_baudrate",baudrate_,baudrate_);

    quadruped_common::param<std::string>(nh_private_, "tf_parent_frame_id", tf_parent_frame_id_, "imu_base");
	quadruped_common::param<std::string>(nh_private_, "tf_frame_id", tf_frame_id_, "imu_link");
	quadruped_common::param<std::string>(nh_private_, "frame_id", frame_id_, "base_link");
	quadruped_common::param<double>(nh_private_, "time_offset_in_seconds", time_offset_in_seconds_, 0.0);
	quadruped_common::param<bool>(nh_private_, "broadcast_tf", broadcast_tf_, true);
	quadruped_common::param<double>(nh_private_, "linear_acceleration_stddev", linear_acceleration_stddev_, 0.0);
	quadruped_common::param<double>(nh_private_, "angular_velocity_stddev", angular_velocity_stddev_, 0.0);
	quadruped_common::param<double>(nh_private_, "orientation_stddev", orientation_stddev_, 0.0);
    quadruped_common::param<bool>(nh_private_, "publish_auxiliary_topics",
                                  publish_auxiliary_topics_, false);

    // 保留的代码示例（当前未启用）：
    // sensor_msgs::msg::Imu g_imu;
	g_imu_.header.frame_id = frame_id_;

	g_imu_.linear_acceleration_covariance[0] = linear_acceleration_stddev_;
	g_imu_.linear_acceleration_covariance[4] = linear_acceleration_stddev_;
	g_imu_.linear_acceleration_covariance[8] = linear_acceleration_stddev_;

	g_imu_.angular_velocity_covariance[0] = angular_velocity_stddev_;
	g_imu_.angular_velocity_covariance[4] = angular_velocity_stddev_;
	g_imu_.angular_velocity_covariance[8] = angular_velocity_stddev_;

	g_imu_.orientation_covariance[0] = orientation_stddev_;
	g_imu_.orientation_covariance[4] = orientation_stddev_;
	g_imu_.orientation_covariance[8] = orientation_stddev_;

    // 数据缓冲区
    data_buffer_ptr_ = boost::shared_ptr<boost::circular_buffer<char> >(new boost::circular_buffer<char>(buffer_size_));

    // 读取串口数据所需的变量
    index_    = 0;
    mode_     = 0;
    bytes_    = 0;
    checksum_ = 0;


    initSerial();
    if (!rclcpp::ok()) return;


    /*********     参数设置   ********/

    //产品信息相关
    sub_product_info_ = nh_->create_subscription<std_msgs::msg::Int8>("production_query", 1, std::bind(&YesenseDriver::onProductionInformationQuery, this, std::placeholders::_1));

    //波特率相关
    sub_baudrate_request_ = nh_->create_subscription<std_msgs::msg::Empty>("baudrate_query", 1, std::bind(&YesenseDriver::onBaudrateQuery, this, std::placeholders::_1));
    sub_baudrate_setting_ = nh_->create_subscription<std_msgs::msg::UInt8>("baudrate_setting", 1, std::bind(&YesenseDriver::onBaudrateSetting, this, std::placeholders::_1));

    //频率相关
    sub_frequency_request_ = nh_->create_subscription<std_msgs::msg::Empty>("freequency_query", 1, std::bind(&YesenseDriver::onFrequencyQuery, this, std::placeholders::_1));
    sub_frequency_setting_ = nh_->create_subscription<std_msgs::msg::UInt8>("freequency_setting", 1, std::bind(&YesenseDriver::onFrequencySetting, this, std::placeholders::_1));

    //输出内容相关
    sub_output_content_request_ = nh_->create_subscription<std_msgs::msg::Empty>("output_content_query", 1, std::bind(&YesenseDriver::onOutputContentQuery, this, std::placeholders::_1));
    sub_output_content_setting_ = nh_->create_subscription<std_msgs::msg::UInt8>("output_content_setting", 1, std::bind(&YesenseDriver::onOutputContentSetting, this, std::placeholders::_1));

    sub_standard_request_ = nh_->create_subscription<std_msgs::msg::UInt8>("standard_param_query", 1, std::bind(&YesenseDriver::onStandardParamQuery, this, std::placeholders::_1));
    sub_standard_setting_ = nh_->create_subscription<std_msgs::msg::UInt8>("standard_param_setting", 1, std::bind(&YesenseDriver::onStandardParamSetting, this, std::placeholders::_1));

    sub_mode_request_ = nh_->create_subscription<std_msgs::msg::UInt8>("mode_query", 1, std::bind(&YesenseDriver::onModeSettingQuery, this, std::placeholders::_1));
    sub_mode_setting_ = nh_->create_subscription<std_msgs::msg::UInt8>("mode_setting", 1, std::bind(&YesenseDriver::onModeSettingSetting, this, std::placeholders::_1));

    sub_nmea_request_ = nh_->create_subscription<std_msgs::msg::Empty>("nmea_query", 1, std::bind(&YesenseDriver::onNmeaQuery, this, std::placeholders::_1));
    sub_nmea_setting_ = nh_->create_subscription<std_msgs::msg::UInt8>("nmea_setting", 1, std::bind(&YesenseDriver::onNmeaSetting, this, std::placeholders::_1));

    sub_gyro_bias_estimate_ = nh_->create_subscription<std_msgs::msg::String>("yesense/gyro_bias_estimate", 1, std::bind(&YesenseDriver::on_gyro_bias_estimate, this, std::placeholders::_1));

    // 订阅数据。
    imu_pub_        = nh_->create_publisher<sensor_msgs::msg::Imu>("imu/data", rclcpp::SensorDataQoS().keep_last(2));
    // 保留的代码示例（当前未启用）：
    // imu_pub_        = nh_->create_publisher<sensor_msgs::msg::Imu>("imu/data", 100);

    imu_pose_pub_   = nh_->create_publisher<geometry_msgs::msg::PoseStamped>("pose", 100);
	imu_marker_pub_ = nh_->create_publisher<visualization_msgs::msg::Marker>("imu/marker", 100);
	imu_data_pub_ = nh_->create_publisher<yesense_imu::msg::YesenseImuAllData>("imu/original_data", 100);
	imu_path_pub_ = nh_->create_publisher<nav_msgs::msg::Path>("imu/paths", 100);

	imu_all_data_pub_ = nh_->create_publisher<yesense_imu::msg::YesenseImuAllData>("yesense/all_data", 100);
	imu_gnss_data_pub_ = nh_->create_publisher<yesense_imu::msg::YesenseImuGnssData>("yesense/gnss_data", 100);
	imu_gps_data_pub_ = nh_->create_publisher<yesense_imu::msg::YesenseImuGpsData>("yesense/gps_data", 100);
    imu_status_pub_ = nh_->create_publisher<yesense_imu::msg::YesenseImuStatus>("yesense/imu_status", 100);
    imu_sensor_data_pub_ = nh_->create_publisher<yesense_imu::msg::YesenseImuSensorData>("yesense/sensor_data", 100);
    imu_velocity_pub_ = nh_->create_publisher<yesense_imu::msg::YesenseImuVelocity>("yesense/velocity", rclcpp::SensorDataQoS().keep_last(2));
    pub_cmd_exec_resp_ = nh_->create_publisher<yesense_imu::msg::YesenseImuCmdResp>("yesense/command_resp", 100);

    // 保留的代码示例（当前未启用）：
    // initSerial();

    deseralize_thread_ = boost::thread(boost::bind(&YesenseDriver::_spin,this));
}

YesenseDriver::~YesenseDriver()
{
    RCLCPP_INFO(rclcpp::get_logger("yesense_imu"), "Close yesense device.");
    configured_ = false;
    buffer_condition_.notify_all();
    if (deseralize_thread_.joinable()) deseralize_thread_.join();
    if (serial_.isOpen()) serial_.close();
    data_buffer_ptr_.reset();
}

void YesenseDriver::run()
{
    try
    {
        rclcpp::WallRate rate(2000);

        while(rclcpp::ok())
        {
            // 从串口读取数据。
            if (serial_.available())
            {
                data_ = serial_.read(serial_.available());
                // 保留的代码示例（当前未启用）：
                // RCLCPP_INFO(rclcpp::get_logger("yesense_imu"), "Read data size: %ld",data_.length());

                std::size_t dropped = 0U;
                {
                    boost::mutex::scoped_lock lock(m_mutex_);
                    const std::size_t free_space =
                        data_buffer_ptr_->capacity() - data_buffer_ptr_->size();
                    const std::size_t accepted =
                        std::min(free_space, data_.size());
                    for (std::size_t index = 0U; index < accepted; ++index) {
                        data_buffer_ptr_->push_back(data_[index]);
                    }
                    dropped = data_.size() - accepted;
                    dropped_serial_bytes_ += dropped;
                }
                buffer_condition_.notify_one();
                if (dropped > 0U) {
                    RCLCPP_ERROR_THROTTLE(
                        nh_->get_logger(), *nh_->get_clock(), 1000,
                        "IMU receive buffer overflow: dropped %zu bytes, total=%llu",
                        dropped,
                        static_cast<unsigned long long>(dropped_serial_bytes_));
                }

            }

            rclcpp::spin_some(nh_);
            rate.sleep();
        }

        RCLCPP_WARN(rclcpp::get_logger("yesense_imu"), "ROS Exited !");
    }
    catch (std::exception &err)
    {
        RCLCPP_ERROR(rclcpp::get_logger("yesense_imu"), "error in 'run' function, msg: %s", err.what());
    }
}

int YesenseDriver::serial_pid_vid(const char *name)
{
    int pid, vid;
    int r = 0;
    struct sp_port *port;

    sp_get_port_by_name(name, &port);
    sp_open(port, SP_MODE_READ);
    if (sp_get_port_usb_vid_pid(port, &vid, &pid) != SP_OK)
    {
        r = -1;
    }
    else
    {
        if (pid == 0x5543 && vid == 0x5953)
        {
            r = 1;
        }
    }
    // 保留的代码示例（当前未启用）：
    // std::cout << "Port: " << name << ", PID: 0x" << std::hex << pid << ", VID: 0x" << vid << std::dec << std::endl;

    // 关闭端口
    sp_close(port);
    sp_free_port(port);

    return r;
}

std::vector<std::string> list_serial_ports(const std::string& full_prefix)
{
    std::string base_path = full_prefix.substr(0, full_prefix.rfind('/') + 1);
    std::string prefix = full_prefix.substr(full_prefix.rfind('/') + 1);
    std::vector<std::string> serial_ports;
    DIR *directory;
    struct dirent *entry;

    directory = opendir(base_path.c_str());
    if (!directory)
    {
        std::cerr << "Could not open the directory " << base_path << std::endl;
        return serial_ports; // 无法打开目录时返回空向量。
    }

    while ((entry = readdir(directory)) != NULL)
    {
        std::string entryName = entry->d_name;
        if (entryName.find(prefix) == 0)
        { // 检查条目名称是否以给定前缀开头。
            serial_ports.push_back(base_path + entryName);
        }
    }

    closedir(directory);

    // 按升序排列向量。
    std::sort(serial_ports.begin(), serial_ports.end());

    return serial_ports;
}

void YesenseDriver::initSerial()
{
    while (rclcpp::ok() && !serial_.isOpen())
    {
        try
        {
            // 保留的代码示例（当前未启用）：
            // bool flag = false;

            // 保留的代码示例（当前未启用）：
            // std::vector<std::string> ports = list_serial_ports(port_);
            // for (const std::string& port : ports)
            // {
            //     if (serial_pid_vid(port.c_str()) > 0)
            //     {
            //         RCLCPP_INFO(rclcpp::get_logger("yesense_imu"), "IMU serial port:%s, rate:%d", port.c_str(), baudrate_);
            //         port_ = port;
            //         flag = true;
            //         break;
            //     }
            // }
            // if (flag == false)
            // {
            //     RCLCPP_ERROR(rclcpp::get_logger("yesense_imu"), "Cannot find the IMU serial port number, please check if the USB connection is normal");
            //     exit(-1);
            // }

            serial_.setPort(port_);
            serial_.setBaudrate(baudrate_);
            serial::Timeout to = serial::Timeout::simpleTimeout(1000);
            serial_.setTimeout(to);
            serial_.open();
        }
        catch (serial::IOException &e)
        {
            RCLCPP_INFO(rclcpp::get_logger("yesense_imu"), "Unable to open serial port: %s ,Trying again in 5 seconds.",serial_.getPort().c_str());
            rclcpp::sleep_for(std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::duration<double>(5)));
        }
    }

    if (serial_.isOpen())
    {
        RCLCPP_INFO(rclcpp::get_logger("yesense_imu"), "Serial port: %s initialized and opened.", serial_.getPort().c_str());

        configured_ = true;
    }
}

void YesenseDriver::onProductionInformationQuery(const std_msgs::msg::Int8::ConstSharedPtr& msg)
{
    boost::shared_array<uint8_t> buffer = boost::shared_array<uint8_t>(new uint8_t[64]);
    if(msg->data == 1) //查询软件版本信息
    {
        // 帧头。
        buffer[0] = 0x59;
        buffer[1] = 0x53;

        // 类别。
        buffer[2]    = PORDUCTION_INFO;

        // 标识和长度。
        unsigned short id_length = 0;

        //设置id 为 0
        // id_length |= 0 << 0;

        //长度设置
        id_length |= (1 << 3);

        buffer[3] = id_length & 0xff;
		buffer[4] = id_length >> 8 & 0xff;

        // 数据。
        buffer[5] = 0x02;

        // CRC 校验。
        uint8_t ck1=0, ck2=0;
        for(int i=0;i<4;i++)
        {
            ck1 += buffer[2+i];
            ck2 += ck1;
        }

        buffer[6] = ck1;
        buffer[7] = ck2;
    }
    else if(msg->data == 2)
    {
        //查询产品信息
        //header
        buffer[0] = 0x59;
        buffer[1] = 0x53;

        // 类别。
        buffer[2]    = PORDUCTION_INFO;

        // 标识和长度。
        unsigned short id_length = 0;

        //长度设置
        id_length |= (1 << 3);

        buffer[3] = id_length & 0xff;
		buffer[4] = id_length >> 8 & 0xff;

        // 数据。
        buffer[5] = 0x04;

        // CRC 校验。
        uint8_t ck1=0, ck2=0;
        for(int i=0;i<4;i++)
        {
            ck1 += buffer[2+i];
            ck2 += ck1;
        }

        buffer[6] = ck1;
        buffer[7] = ck2;
    }

#if(ENBALE_DEBUG_OUTPUT)
    std::cout<<"Write data to yesense: "<<std::endl;
    for(int i=0;i<8;i++)
        printf("%02X ", buffer[i]);
    std::cout<<std::endl;
#endif//

#if(ENABLE_SERIAL_INPUT)
    if(serial_.isOpen())
    {
        int size = serial_.write(buffer.get(),8);

        //暂时不考虑写入不成功的情况
        if(size == 8)
        {
            {
                boost::mutex::scoped_lock lock(m_response_mutex_);
                wait_response_flag_ = true;

                param_class_ = buffer[2];
                param_id_    = (buffer[3] & 0x07);
            }
        }
    }
#endif//
}

/*
 *查询当前波特率的值
*/
void YesenseDriver::onBaudrateQuery(const std_msgs::msg::Empty::ConstSharedPtr& msg)
{
    boost::shared_array<uint8_t> buffer = boost::shared_array<uint8_t>(new uint8_t[64]);

    // 帧头。
    buffer[0] = 0x59;
    buffer[1] = 0x53;

    // 类别。
    buffer[2]    = BAUDRATE;

    // 标识和长度。
    unsigned short id_length = 0;

    //设置id 为 0（查询）
    // id_length |= 0 << 0;

    //长度设置为0
    // id_length |= (1 << 3);

    buffer[3] = id_length & 0xff;
    buffer[4] = id_length >> 8 & 0xff;

    // CRC 校验。
    uint8_t ck1=0, ck2=0;
    for(int i=0;i<3;i++)
    {
        ck1 += buffer[2+i];
        ck2 += ck1;
    }

    buffer[5] = ck1;
    buffer[6] = ck2;

#if(ENBALE_DEBUG_OUTPUT)
    std::cout<<"Write data to yesense: "<<std::endl;
    for(int i=0;i<7;i++)
        printf("%02X ", buffer[i]);
    std::cout<<std::endl;
#endif//

#if(ENABLE_SERIAL_INPUT)
    if(serial_.isOpen())
    {
        int size = serial_.write(buffer.get(),7);

        if(size == 7)
        {
            {
                boost::mutex::scoped_lock lock(m_response_mutex_);
                wait_response_flag_ = true;

                param_class_ = buffer[2];
                param_id_    = (buffer[3] & 0x07);
            }
        }
    }
#endif//
}

/*
 *设置波特率
*/
void YesenseDriver::onBaudrateSetting(const std_msgs::msg::UInt8::ConstSharedPtr& msg)
{
    boost::shared_array<uint8_t> buffer = boost::shared_array<uint8_t>(new uint8_t[64]);

    // 帧头。
    buffer[0] = 0x59;
    buffer[1] = 0x53;

    // 类别。
    buffer[2]    = BAUDRATE;

    // 标识和长度。
    unsigned short id_length = 0;

    //设置id  (最高位表示写入到内存或者flash)
    if(msg->data >> 7 & 0x01 )
        id_length |= 1 << 0;     //设置到memery
    else
        id_length |= 1 << 1;     //设置到flash

    //长度设置为1
    id_length |= (1 << 3);


    buffer[3] = id_length & 0xff;
    buffer[4] = id_length >> 8 & 0xff;

    // 数据。
    buffer[5] = (msg->data) & 0x0f;

    // CRC 校验。
    uint8_t ck1=0, ck2=0;
    for(int i=0;i<4;i++)
    {
        ck1 += buffer[2+i];
        ck2 += ck1;
    }

    // CRC 校验值。
    buffer[6] = ck1;
    buffer[7] = ck2;

#if(ENBALE_DEBUG_OUTPUT)
    std::cout<<"Write data to yesense: "<<std::endl;
    for(int i=0;i<8;i++)
        printf("%02X ", buffer[i]);
    std::cout<<std::endl;
#endif//

#if(ENABLE_SERIAL_INPUT)
    if(serial_.isOpen())
    {
        int size = serial_.write(buffer.get(),8);
        if(size == 8)
        {
            {
                boost::mutex::scoped_lock lock(m_response_mutex_);
                wait_response_flag_ = true;

                param_class_ = buffer[2];
                param_id_    = (buffer[3] & 0x07);
            }
        }
    }
#endif//

}

/*
 *查询输出频率
*/
void YesenseDriver::onFrequencyQuery(const std_msgs::msg::Empty::ConstSharedPtr& msg)
{
    boost::shared_array<uint8_t> buffer = boost::shared_array<uint8_t>(new uint8_t[64]);

    // 帧头。
    buffer[0] = 0x59;
    buffer[1] = 0x53;

    // 类别。
    buffer[2]    = OUTPUT_FREEQUENCY;

    // 标识和长度。
    unsigned short id_length = 0;

    //设置id 为 0（查询）
    // id_length |= 0 << 0;

    //长度设置为0
    // id_length |= (1 << 3);

    buffer[3] = id_length & 0xff;
    buffer[4] = id_length >> 8 & 0xff;

    // CRC 校验。
    uint8_t ck1=0, ck2=0;
    for(int i=0;i<3;i++)
    {
        ck1 += buffer[2+i];
        ck2 += ck1;
    }

    buffer[5] = ck1;
    buffer[6] = ck2;

#if(ENBALE_DEBUG_OUTPUT)
    std::cout<<"Write data to yesense: "<<std::endl;
    for(int i=0;i<7;i++)
        printf("%02X ", buffer[i]);
    std::cout<<std::endl;
#endif//

#if(ENABLE_SERIAL_INPUT)
    if(serial_.isOpen())
    {
        int size = serial_.write(buffer.get(),7);
        if(size == 7)
        {
            {
                boost::mutex::scoped_lock lock(m_response_mutex_);
                wait_response_flag_ = true;

                param_class_ = buffer[2];
                param_id_    = (buffer[3] & 0x07);
            }
        }
    }
#endif//


}

/*
 *设置输出频率
*/
void YesenseDriver::onFrequencySetting(const std_msgs::msg::UInt8::ConstSharedPtr& msg)
{
    boost::shared_array<uint8_t> buffer = boost::shared_array<uint8_t>(new uint8_t[64]);

    // 帧头。
    buffer[0] = 0x59;
    buffer[1] = 0x53;

    // 类别。
    buffer[2]    = OUTPUT_FREEQUENCY;

    // 标识和长度。
    unsigned short id_length = 0;

    //设置id
    if(msg->data >> 7 & 0x01 )
        id_length |= 1 << 0;     //设置到memery    id设置为0
    else
        id_length |= 1 << 1;     //设置到flash     id设置为1

    //长度设置为1
    id_length |= (1 << 3);

    buffer[3] = id_length & 0xff;
    buffer[4] = id_length >> 8 & 0xff;

    //低4位为参数值
    buffer[5] = (msg->data) & 0x0f;

    // CRC 校验。
    uint8_t ck1=0, ck2=0;
    for(int i=0;i<4;i++)
    {
        ck1 += buffer[2+i];
        ck2 += ck1;
    }

    buffer[6] = ck1;
    buffer[7] = ck2;

#if(ENBALE_DEBUG_OUTPUT)
    std::cout<<"Write data to yesense: "<<std::endl;
    for(int i=0;i<8;i++)
        printf("%02X ", buffer[i]);
    std::cout<<std::endl;
#endif//

#if(ENABLE_SERIAL_INPUT)
    if(serial_.isOpen())
    {
        int size = serial_.write(buffer.get(),8);
        if(size == 8)
        {
            {
                boost::mutex::scoped_lock lock(m_response_mutex_);
                wait_response_flag_ = true;

                param_class_ = buffer[2];
                param_id_    = (buffer[3] & 0x07);
            }
        }
    }
#endif//

}

/*
 *查询输出内容
*/
void YesenseDriver::onOutputContentQuery(const std_msgs::msg::Empty::ConstSharedPtr& msg)
{
    boost::shared_array<uint8_t> buffer = boost::shared_array<uint8_t>(new uint8_t[64]);

    // 帧头。
    buffer[0] = 0x59;
    buffer[1] = 0x53;

    // 类别。
    buffer[2]    = OUTPUT_CONTENT;

    // 标识和长度。
    unsigned short id_length = 0;

    //设置id 为 0（查询）
    // id_length |= 0 << 0;

    //长度设置为0
    // id_length |= (1 << 3);

    buffer[3] = id_length & 0xff;
    buffer[4] = id_length >> 8 & 0xff;

    // CRC 校验。
    uint8_t ck1=0, ck2=0;
    for(int i=0;i<3;i++)
    {
        ck1 += buffer[2+i];
        ck2 += ck1;
    }

    buffer[5] = ck1;
    buffer[6] = ck2;

#if(ENBALE_DEBUG_OUTPUT)
    std::cout<<"Write data to yesense: "<<std::endl;
    for(int i=0;i<7;i++)
        printf("%02X ", buffer[i]);
    std::cout<<std::endl;
#endif//

#if(ENABLE_SERIAL_INPUT)
    if(serial_.isOpen())
    {
        int size = serial_.write(buffer.get(),7);

        if(size == 7)
        {
            {
                boost::mutex::scoped_lock lock(m_response_mutex_);
                wait_response_flag_ = true;

                param_class_ = buffer[2];
                param_id_    = (buffer[3] & 0x07);
            }
        }
    }
#endif//

}

/*
 *设置输出内容
*/
void YesenseDriver::onOutputContentSetting(const std_msgs::msg::UInt8::ConstSharedPtr& msg)
{
    boost::shared_array<uint8_t> buffer = boost::shared_array<uint8_t>(new uint8_t[64]);

    // 帧头。
    buffer[0] = 0x59;
    buffer[1] = 0x53;

    // 类别。
    buffer[2]    = OUTPUT_CONTENT;

    // 标识和长度。
    unsigned short id_length = 0;

     //设置id
    if(msg->data >> 7 & 0x01 )
        id_length |= 1 << 0;     //设置到memery    id设置为0
    else
        id_length |= 1 << 1;     //设置到flash     id设置为1

    //长度设置为2
    id_length |= (1 << 4);

    buffer[3] = id_length & 0xff;
    buffer[4] = id_length >> 8 & 0xff;

    //低4位为参数值
    uint8_t data_type = (msg->data) & 0x0f;
    if(data_type == 0x00)
    {
        //全部不输出
        buffer[5] = 0x00;
        buffer[6] = 0x00;
    }
    else if (data_type == 0x01)
    {
        //输出加计、陀螺、磁、欧拉、四元素
        buffer[5] = 0xf8;
        buffer[6] = 0x00;
    }
    else if(data_type == 0x02)
    {
        //输出位置、速度、UTC、加计、陀螺、磁、欧拉、四元素
        buffer[5] = 0xff;
        buffer[6] = 0x00;
    }

    // CRC 校验。
    uint8_t ck1=0, ck2=0;
    for(int i=0;i<5;i++)
    {
        ck1 += buffer[2+i];
        ck2 += ck1;
    }

    buffer[7] = ck1;
    buffer[8] = ck2;

#if(ENBALE_DEBUG_OUTPUT)
    std::cout<<"Write data to yesense: "<<std::endl;
    for(int i=0;i<9;i++)
        printf("%02X ", buffer[i]);
    std::cout<<std::endl;
#endif//

#if(ENABLE_SERIAL_INPUT)
    if(serial_.isOpen())
    {
        int size = serial_.write(buffer.get(),9);

        if(size == 9)
        {
            {
                boost::mutex::scoped_lock lock(m_response_mutex_);
                wait_response_flag_ = true;

                param_class_ = buffer[2];
                param_id_    = (buffer[3] & 0x07);
            }
        }
    }
#endif//

}

 // 标准参数设置相关0x05
void YesenseDriver::onStandardParamQuery(const std_msgs::msg::UInt8::ConstSharedPtr& msg)
{
    boost::shared_array<uint8_t> buffer = boost::shared_array<uint8_t>(new uint8_t[64]);

    // 帧头。
    buffer[0] = 0x59;
    buffer[1] = 0x53;

    // 类别。
    buffer[2]    = STANDARD_PARAM;

    // 标识和长度。
    unsigned short id_length = 0;

    //设置id 为 0（查询）
    // id_length |= 0 << 0;

    //长度设置为1
    id_length |= (1 << 3);

    buffer[3] = id_length & 0xff;
    buffer[4] = id_length >> 8 & 0xff;

    if(msg->data == 1)
        buffer[5] = 0x03;    //陀螺用户零偏
    else if(msg->data ==2)
        buffer[5] = 0x81;    //读静态阈值

    // CRC 校验。
    uint8_t ck1=0, ck2=0;
    for(int i=0;i<4;i++)
    {
        ck1 += buffer[2+i];
        ck2 += ck1;
    }

    buffer[6] = ck1;
    buffer[7] = ck2;

#if(ENBALE_DEBUG_OUTPUT)
    std::cout<<"Write data to yesense: "<<std::endl;
    for(int i=0;i<8;i++)
        printf("%02X ", buffer[i]);
    std::cout<<std::endl;
#endif//

#if(ENABLE_SERIAL_INPUT)
    if(serial_.isOpen())
    {
        int size = serial_.write(buffer.get(),8);

        if(size == 8)
        {
            {
                boost::mutex::scoped_lock lock(m_response_mutex_);
                wait_response_flag_ = true;

                param_class_ = buffer[2];
                param_id_    = (buffer[3] & 0x07);
            }
        }
    }
#endif//

}

//标准参数设置0x05
void YesenseDriver::onStandardParamSetting(const std_msgs::msg::UInt8::ConstSharedPtr& msg)
{
    boost::shared_array<uint8_t> buffer = boost::shared_array<uint8_t>(new uint8_t[64]);

    int pkg_length = 0;

    // 帧头。
    buffer[0] = 0x59;
    buffer[1] = 0x53;

    // 类别。
    buffer[2]    = STANDARD_PARAM;

    // 标识和长度。
    unsigned short id_length = 0;

    //设置id
    if(msg->data >> 7 & 0x01 )
    {
        //设置到memery
        buffer[3]    = 0x71;
        buffer[4]    = 0x00;

        buffer[5]     = 0x03;   buffer[6]    = 0x0C;    buffer[7]     = 0x00;    buffer[8]     = 0x00;    buffer[9]     = 0x00;   buffer[10]    = 0x00;
        buffer[11]    = 0x00;   buffer[12]   = 0x00;    buffer[13]    = 0x00;    buffer[14]    = 0x00;    buffer[15]    = 0x00;   buffer[16]    = 0x00;
        buffer[17]    = 0x00;   buffer[18]   = 0x00;

        // CRC 校验。
        uint8_t ck1=0, ck2=0;
        for(int i=0;i<17;i++)
        {
            ck1 += buffer[2+i];
            ck2 += ck1;
        }
        buffer[19]   = ck1;
        buffer[20]   = ck2;

        pkg_length = 21;
    }
    else
    {
        //设置到flash     id设置为2
        uint8_t mode = msg->data & 0x0f;
        if(mode == 1)
        {
            //姿态角设置为0
            buffer[3]    = 0x32;
            buffer[4]    = 0x00;

            buffer[5]     = 0x11;   buffer[6]    = 0x04;    buffer[7]     = 0x00;    buffer[8]     = 0x00;    buffer[9]     = 0x00;   buffer[10]    = 0x00;

            // CRC 校验。
            uint8_t ck1=0, ck2=0;
            for(int i=0;i<9;i++)
            {
                ck1 += buffer[2+i];
                ck2 += ck1;
            }
            buffer[11]   = ck1;
            buffer[12]   = ck2;

            pkg_length = 13;
        }
        else if(mode ==2)
        {
            //航向设置为0
            buffer[3]    = 0x22;
            buffer[4]    = 0x00;

            buffer[5]     = 0x12;   buffer[6]    = 0x02;    buffer[7]     = 0x00;    buffer[8]     = 0x00;

            // CRC 校验。
            uint8_t ck1=0, ck2=0;
            for(int i=0;i<7;i++)
            {
                ck1 += buffer[2+i];
                ck2 += ck1;
            }
            buffer[9]   = ck1;
            buffer[10]   = ck2;

            pkg_length = 11;
        }
        else if(mode == 3)
        {
            //陀螺用户零偏差置0
            buffer[3]    = 0x72;
            buffer[4]    = 0x00;

            buffer[5]    = 0x03;  buffer[6]     = 0x0C;  buffer[7]     = 0x00;  buffer[8]     = 0x00;   buffer[9]    = 0x00;
            buffer[10]   = 0x00;  buffer[11]    = 0x00;  buffer[12]    = 0x00;  buffer[13]    = 0x00;   buffer[14]   = 0x00;
            buffer[15]   = 0x00;  buffer[16]    = 0x00;  buffer[17]    = 0x00;  buffer[18]    = 0x00;

            // CRC 校验。
            uint8_t ck1=0, ck2=0;
            for(int i=0;i<17;i++)
            {
                ck1 += buffer[2+i];
                ck2 += ck1;
            }
            buffer[19]   = ck1;
            buffer[20]   = ck2;

            pkg_length = 21;
        }
    }

#if(ENBALE_DEBUG_OUTPUT)
    std::cout<<"Write data to yesense[YesenseDriver::onStandardParamSetting]: "<<std::endl;
    for(int i=0;i<pkg_length;i++)
        printf("%02X ", buffer[i]);
    std::cout<<std::endl;
#endif//

#if(ENABLE_SERIAL_INPUT)
    if(serial_.isOpen())
    {
        int size = serial_.write(buffer.get(),pkg_length);

        if(size == pkg_length)
        {
            {
                boost::mutex::scoped_lock lock(m_response_mutex_);
                wait_response_flag_ = true;

                param_class_ = buffer[2];
                param_id_    = (buffer[3] & 0x07);
            }
        }
    }
#endif//


}

// 模式设置相关0x4D
void YesenseDriver::onModeSettingQuery(const std_msgs::msg::UInt8::ConstSharedPtr& msg)
{
    boost::shared_array<uint8_t> buffer = boost::shared_array<uint8_t>(new uint8_t[64]);

    // 帧头。
    buffer[0] = 0x59;
    buffer[1] = 0x53;

    // 类别。
    buffer[2]    = MODE_SETTING;

    // 标识和长度。
    unsigned short id_length = 0;

    //长度设置为1
    id_length |= (1 << 3);

    buffer[3] = id_length & 0xff;
    buffer[4] = id_length >> 8 & 0xff;

    if(msg->data == 1)
        buffer[5] = 0x02;
    else if(msg->data ==2)
        buffer[5] = 0x20;
    else if(msg->data ==3)
        buffer[5] = 0x4f;

    // CRC 校验。
    uint8_t ck1=0, ck2=0;
    for(int i=0;i<4;i++)
    {
        ck1 += buffer[2+i];
        ck2 += ck1;
    }

    buffer[6] = ck1;
    buffer[7] = ck2;

#if(ENBALE_DEBUG_OUTPUT)
    std::cout<<"Write data to yesense: "<<std::endl;
    for(int i=0;i<8;i++)
        printf("%02X ", buffer[i]);
    std::cout<<std::endl;
#endif//

#if(ENABLE_SERIAL_INPUT)
    if(serial_.isOpen())
    {
        int size = serial_.write(buffer.get(),8);

        if(size == 8)
        {
            {
                boost::mutex::scoped_lock lock(m_response_mutex_);
                wait_response_flag_ = true;

                param_class_ = buffer[2];
                param_id_    = (buffer[3] & 0x07);
            }
        }
    }
#endif//

}

//0x4D
void YesenseDriver::onModeSettingSetting(const std_msgs::msg::UInt8::ConstSharedPtr& msg)
{
    boost::shared_array<uint8_t> buffer = boost::shared_array<uint8_t>(new uint8_t[64]);

    // 帧头。
    buffer[0] = 0x59;
    buffer[1] = 0x53;

    // 类别。
    buffer[2]    = MODE_SETTING;

    // 标识和长度。
    unsigned short id_length = 0;

    //设置id
    if(msg->data >> 7 & 0x01 )
        id_length |= 1 << 0;     //设置到memery    id设置为0
    else
        id_length |= 1 << 1;     //设置到flash     id设置为1

    //长度设置为2
    id_length |= (1 << 4);

    buffer[3] = id_length & 0xff;
    buffer[4] = id_length >> 8 & 0xff;

    uint8_t mode = msg->data & 0x0f;
    if(mode == 1)
    {
        // 航姿参考系统 AHRS。
        buffer[5] = 0x02;
        buffer[6] = 0x01;
    }
    else if(mode ==2)
    {
        // 垂直参考单元 VRU。
        buffer[5] = 0x02;
        buffer[6] = 0x02;
    }
    else if(mode ==3)
    {
        // 惯性测量单元 IMU。
        buffer[5] = 0x02;
        buffer[6] = 0x03;
    }
    else if(mode ==4)
    {
        // 通用定位模式 GenerPOS。
        buffer[5] = 0x02;
        buffer[6] = 0x04;
    }
    else if(mode ==5)
    {
        // 车载模式 AutoMative。
        buffer[5] = 0x02;
        buffer[6] = 0x05;
    }
    else if(mode ==6)
    {
        // 数据就绪。
        buffer[5] = 0x4f;
        buffer[6] = 0x01;
    }
    else if(mode ==7)
    {
        // 秒脉冲 PPS。
        buffer[5] = 0x4f;
        buffer[6] = 0x02;
    }
    else if(mode == 8)
    {
        // 通用模式。
        buffer[5] = 0x20;
        buffer[6] = 0x01;
    }
     else if(mode == 9)
    {
        // 四足机器人模式。
        buffer[5] = 0x20;
        buffer[6] = 0x02;
    }
     else if(mode == 10)
    {
        //
        buffer[5] = 0x50;
        buffer[6] = 0x01;
    }
    else
        return;

    // CRC 校验。
    uint8_t ck1=0, ck2=0;
    for(int i=0;i<5;i++)
    {
        ck1 += buffer[2+i];
        ck2 += ck1;
    }

    buffer[7] = ck1;
    buffer[8] = ck2;

#if(ENBALE_DEBUG_OUTPUT)
    std::cout<<"Write data to yesense: "<<std::endl;
    for(int i=0;i<9;i++)
        printf("%02X ", buffer[i]);
    std::cout<<std::endl;
#endif//

#if(ENABLE_SERIAL_INPUT)
    if(serial_.isOpen())
    {
        int size = serial_.write(buffer.get(),9);
        if(size == 9)
        {
            {
                boost::mutex::scoped_lock lock(m_response_mutex_);
                wait_response_flag_ = true;

                param_class_ = buffer[2];
                param_id_    = (buffer[3] & 0x07);
            }
        }
    }
#endif//

}

// NMEA输出设置相关0x4E
void YesenseDriver::onNmeaQuery(const std_msgs::msg::Empty::ConstSharedPtr& msg)
{

}


void YesenseDriver::onNmeaSetting(const std_msgs::msg::UInt8::ConstSharedPtr& msg)
{

}


void YesenseDriver::on_gyro_bias_estimate(const std_msgs::msg::String::ConstSharedPtr& msg)
{
#define BIAS_EST_ON  "\x59\x53\x4D\x11\x00\x51\x01\xB0\x68"
#define BIAS_EST_OFF "\x59\x53\x4D\x11\x00\x51\x02\xB1\x69"
#define BIAS_EST_GET "\x59\x53\x4D\x08\x00\x51\xA6\x9D"

    std::string cmd = boost::to_lower_copy(msg.get()->data);
    std::string err_msg = "";

    uint8_t *ys_cmd   = NULL;
    size_t ys_cmd_len = 0;

    param_prev_topic_id_  = "yesense/gyro_bias_estimate";
    param_prev_topic_cmd_ = cmd;

    if (cmd == "enable")
    {
        ys_cmd = (uint8_t *)BIAS_EST_ON;
        ys_cmd_len = sizeof(BIAS_EST_ON);
    }
    else if (cmd == "disable")
    {
        ys_cmd = (uint8_t *)BIAS_EST_OFF;
        ys_cmd_len = sizeof(BIAS_EST_OFF);
    }
    else if (cmd == "query")
    {
        ys_cmd = (uint8_t *)BIAS_EST_GET;
        ys_cmd_len = sizeof(BIAS_EST_GET);
    }
    else
    {
        err_msg = "Invalid command: '" + cmd + "'";
        goto fail;
    }

    if(!serial_.isOpen())
    {
        err_msg = "serial port is not opened !";
        goto fail;
    }

    //
    {
        int size = serial_.write(ys_cmd, ys_cmd_len);
        if (size != ys_cmd_len)
        {
            err_msg = "serial write failed !, req_size != writed_size !";
            goto fail;
        }

        {
            boost::mutex::scoped_lock lock(m_response_mutex_);
            wait_response_flag_ = true;
            param_class_ = ys_cmd[2];
            param_id_    = ys_cmd[3] & 0x07;
        }
    }

    return;

fail:
    yesense_imu::msg::YesenseImuCmdResp resp_msg;
    resp_msg.id  = param_prev_topic_id_;
    resp_msg.cmd = param_prev_topic_cmd_;
    resp_msg.msg = err_msg;
    resp_msg.success = false;
    pub_cmd_exec_resp_->publish(resp_msg);
}

// 执行任意 Yesense 命令。
/* 保留的代码示例（当前未启用）：
 * void YesenseDriver::onExecYesenseCmd(const std_msgs::msg::String::ConstSharedPtr& msg)
 * {
 *     std::vector<std::string> sList;
 *
 *     boost::split(sList, msg.get()->data, boost::is_any_of(" "), boost::token_compress_on);
 *
 *     if (sList.size() == 0)
 *         return;
 *
 *     size_t bufferSize = sList.size();
 *     boost::shared_array<uint8_t> buffer = boost::shared_array<uint8_t>(new uint8_t[bufferSize]);
 *
 *     for (int i = 0; i < bufferSize; i++)
 *     {
 *         const char *str = sList[i].c_str();
 *         char *endPtr = NULL;
 *         buffer[i] = (uint8_t)strtol(str, &endPtr, 16);
 *     }
 *
 *     std::cout << "tx -> '";
 *     for(int i = 0; i < bufferSize; i++) printf("%02X ", buffer[i]);
 *     std::cout << "'" << std::endl;
 *
 *     if(serial_.isOpen())
 *     {
 *         int size = serial_.write(buffer.get(), bufferSize);
 *
 *         if (size == bufferSize)
 *         {
 *             {
 *                 boost::mutex::scoped_lock lock(m_response_mutex_);
 *                 wait_response_flag_ = true;
 *
 *                 param_class_ = buffer[2];
 *                 param_id_    = (buffer[3] & 0x07);
 *             }
 *         }
 *     }
 * } */

void YesenseDriver::_spin()
{
    try
    {
        this->spin();
    }
    catch (std::exception &err)
    {
        RCLCPP_ERROR(rclcpp::get_logger("yesense_imu"), "error in 'spin', msg: %s", err.what());
    }
}

void YesenseDriver::spin()
{
    uint8_t data = 0x00;
    uint8_t prev_data = 0x00;

    uint16_t tid = 0x00;
    uint16_t prev_tid = 0x00;
    std::uint64_t lost_frame_count = 0U;

    uint32_t gps_header_sum;

    while(rclcpp::ok() && configured_.load())
    {
        std::string batch;
        {
            boost::unique_lock<boost::mutex> lock(m_mutex_);
            while (data_buffer_ptr_->empty() && rclcpp::ok() &&
                   configured_.load()) {
                buffer_condition_.wait(lock);
            }
            batch.reserve(data_buffer_ptr_->size());
            while (!data_buffer_ptr_->empty()) {
                batch.push_back(data_buffer_ptr_->front());
                data_buffer_ptr_->pop_front();
            }
        }
        for (const char byte : batch)
        {
            // 保留的代码示例（当前未启用）：
            // RCLCPP_INFO(rclcpp::get_logger("yesense_imu"), "Buffer remain size: %d",data_buffer_ptr_->size());

            data = static_cast<uint8_t>(byte);

            if (mode_ == MODE_MESSAGE)            /* 正在接收消息数据。 */
            {
                ck1_ += data;
                ck2_ += ck1_;

                // 保留的代码示例（当前未启用）：
                // RCLCPP_INFO(rclcpp::get_logger("yesense_imu"), "ck_1: 0x%02x, ck_2: 0x%02x", ck1_, ck2_);
                /* 保留的代码示例（当前未启用）：
                 * if (prev_data == 0x59 && data == 0x53)
                 *                 {
                 *                     RCLCPP_WARN(rclcpp::get_logger("yesense_imu"), "Found '0x59 0x53' header in message !, TID: %d", tid);
                 *                 } */

                prev_data = data; // 保存上一个数据字节。

                if (!(index_ < DATA_BUF_SIZE)) { throw std::runtime_error("Yesense packet index exceeds buffer capacity"); }
                message_in_[index_++] = data;
                bytes_--;
                if (bytes_ == 0)                  /* 检查消息是否完整；完整时执行校验。 */
                    mode_ = MODE_CHECKSUM_L;
            }
            else if (mode_ == MODE_HEADER1)
            {
                if (data == 0x59)
                {
                    mode_++;
                    // 保留的代码示例（当前未启用）：
                    // last_msg_timeout_time = c_time + SERIAL_MSG_TIMEOUT;
                }
                else if(data == '$') /* 是否为 GPS 消息？ */
                {
                    mode_ = MODE_GPS_RAW;
                    gps_buf_index = 0;
                    gps_header_sum = 0;
                    gps_buf[gps_buf_index++] = data;
                }
            }
            else if(mode_ == MODE_GPS_RAW)
            {
                if (!(gps_buf_index < DATA_BUF_SIZE)) { throw std::runtime_error("Yesense packet index exceeds buffer capacity"); }

                gps_buf[gps_buf_index++] = data;

                if (isgraph(data) || data == '\r' || data == '\n')
                {
                    if (gps_buf_index <= 6)
                    {
                        if (isalpha(data))
                            gps_header_sum += data;
                        else
                            mode_ = MODE_HEADER1;
                    }

                    if (data == '\r') /* 帧结束，退出。 */
                    {
                        mode_ = MODE_HEADER1;
                        gps_buf[gps_buf_index - 1] = '\0';
                        gsp_raw[gps_header_sum] = std::string((char *)gps_buf);
                    }
                }
                else
                {
                    mode_ = MODE_HEADER1;
                }
            }
            else if(mode_ == MODE_HEADER2)
            {
                if(data == 0x53)
                {
                    // 保留的代码示例（当前未启用）：
                    // RCLCPP_ERROR(rclcpp::get_logger("yesense_imu"), "*************           New frame begin            **************");
                    ck1_ = 0;
                    ck2_ = 0;
                    index_ = 0;

                    mode_++;
                }
                else
                {
                    mode_ = 0;
                }
            }
            else if(mode_ == MODE_TID_L)
            {
                ck1_ += data;
                ck2_ += ck1_;

                // 设置 tid 低字节。
                tid = data;

                //判断是否为参数的返回值
                {
                    boost::mutex::scoped_lock lock(m_response_mutex_);
                    if(wait_response_flag_)
                    {
                        // 此字节可能是类别标识。
                        if(param_class_ == data)
                        {
                            RCLCPP_INFO(rclcpp::get_logger("yesense_imu"), "Almost param response");
                            check_respose_flag_ = true;
                        }
                        else
                        {
                            RCLCPP_INFO(rclcpp::get_logger("yesense_imu"), "Not param response");

                            check_respose_flag_ = false;
                            error_respose_cnt_++;

                            if (error_respose_cnt_ > 10)
                            {
                                wait_response_flag_ = false;
                                error_respose_cnt_  = 0;
                            }
                        }
                    }
                }

                mode_++;
            }
            else if(mode_ == MODE_TID_H)
            {
                ck1_ += data;
                ck2_ += ck1_;

                tid |= ((uint16_t)data) << 8;

                const uint16_t expected_tid = static_cast<uint16_t>(prev_tid + 1U);
                if(prev_tid != 0 && tid != expected_tid)
                {
                    const uint16_t lost = static_cast<uint16_t>(tid - expected_tid);
                    lost_frame_count += lost;
                    RCLCPP_WARN_THROTTLE(
                        nh_->get_logger(), *nh_->get_clock(), 1000,
                        "IMU frame loss: prev_TID=%u cur_TID=%u lost=%u total=%llu",
                        prev_tid, tid, lost,
                        static_cast<unsigned long long>(lost_frame_count));
                }

                prev_tid = tid;

                //判断是否为参数的返回值
                if(check_respose_flag_)
                {
                    boost::mutex::scoped_lock lock(m_response_mutex_);
                    if(wait_response_flag_)
                    {
                        // 此字节可能是类别标识。
                        uint8_t id = data & 0x07;
                        length_low_ = data;
                        if(param_id_ == id)
                        {
                            RCLCPP_INFO(rclcpp::get_logger("yesense_imu"), "Double check param response");
                            check_respose_flag_ = true;
                        }
                        else
                        {
                            RCLCPP_INFO(rclcpp::get_logger("yesense_imu"), "Double not param response");
                            check_respose_flag_ = false;
                        }
                    }
                }
                mode_++;
            }
            else if(mode_ == MODE_LENGTH)
            {
                ck1_ += data;
                ck2_ += ck1_;

                if(check_respose_flag_)
                {
                    //长度为13-bit
                    bytes_ = (length_low_ | data << 8) >> 3;
                    RCLCPP_INFO(rclcpp::get_logger("yesense_imu"), "package length: %d",bytes_);
                }
                else
                {
                    bytes_ = data;
                }

                // 保留的代码示例（当前未启用）：
                // if (!(bytes_ != 0)) { throw std::runtime_error("Yesense packet index exceeds buffer capacity"); }

                if(bytes_ == 0) // 数据包长度为零，重置全部状态并退出循环。
                {
                    ck1_ = 0;
                    ck2_ = 0;
                    index_ = 0;
                    mode_ = 0;
                    bytes_ = 0;
                    break;
                }

                mode_++;
            }
            else if(mode_ == MODE_CHECKSUM_L)
            {
                // 保留的代码示例（当前未启用）：
                // RCLCPP_INFO(rclcpp::get_logger("yesense_imu"), "*********    ck1: %02X, ck2: %02X   ************",ck1_,ck2_);
                if(ck1_ == data)
                {
                    mode_++;
                }
                else
                {
                    // 保留的代码示例（当前未启用）：
                    // RCLCPP_WARN(rclcpp::get_logger("yesense_imu"), "Error checksum L, ck_1: 0x%02x, data: 0x%02x", ck1_, data);

                    // CRC 校验错误。
                    ck1_ = 0;
                    ck2_ = 0;
                    index_ = 0;
                    mode_ = 0;
                    bytes_ = 0;
                    break;
                }
            }
            else if(mode_ == MODE_CHECKSUM_H)
            {
                //检查是否为参数设置的返回值
                if(wait_response_flag_ && check_respose_flag_)
                {
                    // 记录响应日志。
                    {
                        std::cout<<"Response: "<<std::endl;

                        for (int i = 0; i < index_; i++)
                        {
                            printf("%02X ", message_in_[i]);
                        }

                        std::cout<<std::endl;
                    }

                    // 发布响应。
                    {
                        yesense_imu::msg::YesenseImuCmdResp msg;

                        msg.id  = param_prev_topic_id_;
                        msg.cmd = param_prev_topic_cmd_;

                        for (int i = 0; i < index_; i++)
                        {
                            msg.data.push_back(message_in_[i]);
                        }

                        msg.success = index_ > 0 ? (index_ == 1 ? (message_in_[0] == 0) : true) : false;
                        msg.msg = msg.success ? "ok" : "fail";

                        pub_cmd_exec_resp_->publish(msg);
                    }

                    {
                        boost::mutex::scoped_lock lock(m_response_mutex_);
                        wait_response_flag_ = false;
                        check_respose_flag_ = false;
                        error_respose_cnt_  = 0;
                    }

                    continue;
                }


                if(ck2_ == data)
                {
                    // 保留的代码示例（当前未启用）：
                    // RCLCPP_WARN(rclcpp::get_logger("yesense_imu"), "We Received A Vaild Data Pack !");

                    // 解析数据
                    unsigned short pos = 0;
                    int payload_len = index_;
                    payload_data_t *payload = NULL;
                    unsigned char ret = 0xff;
                    bool velocity_valid = false;

                    while(payload_len > 0)
                    {
                        payload = (payload_data_t *)(message_in_ + pos);

                        // 负载无效。
                        if (!(pos < DATA_BUF_SIZE)) { throw std::runtime_error("Yesense packet index exceeds buffer capacity"); }

                        ret = parse_data_by_id(payload->data_id, payload->data_len, (unsigned char *)payload + 2);

                        if((unsigned char)0x01 == ret) // 校验完成。
                        {
                            if (payload->data_id == YESENSE_SPEED_ID) velocity_valid = true;
                            pos += payload->data_len + sizeof(payload_data_t);
                            payload_len -= payload->data_len + sizeof(payload_data_t);
                        }
                        else // 校验失败。
                        {
                            pos++;
                            payload_len--;
                        }
                    }

                    publish_imu(g_output_info, velocity_valid);
                }
                else
                {
                    // CRC 校验错误。
                    RCLCPP_WARN(rclcpp::get_logger("yesense_imu"), "Error checksum H !, TID: %d", tid);
                }

                ck1_ = 0;
                ck2_ = 0;
                index_ = 0;
                mode_ = 0;
                bytes_ = 0;
            }
        }

    }
}

#define EARTH_RADIUS 6378.137 //地球半径
#define Angle_To_Rad(x) (((x) * 3.141592653589793) / 180.0)

void YesenseDriver::update_position_by_gps(const protocol_info_t &imu_data, geometry_msgs::msg::PoseStamped &pose)
{
    // 初始 GPS 位置。
    static double initial_lon, initial_lat, initial_alt;

    // 首次调用时更新初始 GPS 位置。
    if(initial_lon == 0 || initial_lat == 0 || initial_alt == 0)
    {
        RCLCPP_INFO(rclcpp::get_logger("yesense_imu"), "update initial gps location !");

        initial_lon = imu_data.longtidue;
        initial_lat = imu_data.latitude;
        initial_alt = imu_data.altidue;

        pose.pose.position.x = 0.0;
        pose.pose.position.y = 0.0;
        pose.pose.position.z = 0.0;
        return; // 退出。
    }

    // 计算相对位置。
    double radLat1 ,radLat2, radLong1, radLong2, delta_lat, delta_long;

    radLat1 = Angle_To_Rad(initial_lat);
    radLong1 = Angle_To_Rad(initial_lon);
    radLat2 = Angle_To_Rad(imu_data.latitude);
    radLong2 = Angle_To_Rad(imu_data.longtidue);

    // 计算 x 坐标。
	delta_lat = radLat2 - radLat1;
    delta_long = 0;
    double x = 2*asin( sqrt( pow( sin( delta_lat/2 ),2) + cos( radLat1 )*cos( radLat2)*pow( sin( delta_long/2 ),2 ) ));
    x = x*EARTH_RADIUS*1000;

    // 计算 y 坐标。
    delta_lat = 0;
    delta_long = radLong1  - radLong2;
    double y = 2*asin( sqrt( pow( sin( delta_lat/2 ),2) + cos( radLat2 )*cos( radLat2)*pow( sin( delta_long/2 ),2 ) ) );
    y = y*EARTH_RADIUS*1000;

    // 计算 z 坐标。
    double z = imu_data.altidue - initial_alt;

    pose.pose.position.x = x;
    pose.pose.position.y = y;
    pose.pose.position.z = z;
}

void YesenseDriver::publish_imu(const protocol_info_t &imu_data, const bool velocity_valid)
{
    struct ImuToBaseTransform {
        explicit ImuToBaseTransform(const tf2::Quaternion& rotation)
            : q_base_from_imu(rotation)
            , q_imu_from_base(rotation.inverse())
            , r_base_from_imu(rotation)
        {
        }

        tf2::Quaternion q_base_from_imu;
        tf2::Quaternion q_imu_from_base;
        tf2::Matrix3x3 r_base_from_imu;
    };

    // 节点创建一个 YesenseDriver 实例。首个样本到来时缓存固定安装变换，避免逐帧查询参数。
    static const ImuToBaseTransform imu_to_base = [this]() {
        double roll_deg = 90.0;
        double pitch_deg = 0.0;
        double yaw_deg = 0.0;
        quadruped_common::param<double>(nh_private_, "imu_to_base_roll_deg", roll_deg, 90.0);
        quadruped_common::param<double>(nh_private_, "imu_to_base_pitch_deg", pitch_deg, 0.0);
        quadruped_common::param<double>(nh_private_, "imu_to_base_yaw_deg", yaw_deg, 0.0);

        tf2::Quaternion q_base_from_imu;
        q_base_from_imu.setRPY(
            roll_deg * M_PI / 180.0,
            pitch_deg * M_PI / 180.0,
            yaw_deg * M_PI / 180.0
        );
        q_base_from_imu.normalize();

        RCLCPP_INFO(rclcpp::get_logger("yesense_imu"),
            "[IMU] vector transform imu->base RPY(deg)=(%.3f, %.3f, %.3f), "
            "output frame=%s",
            roll_deg,
            pitch_deg,
            yaw_deg,
            frame_id_.c_str()
        );
        return ImuToBaseTransform(q_base_from_imu);
    }();

    // 发布 IMU 消息。
    g_imu_.header.stamp = quadruped_common::system_now();

    // 厂商四元数表示世界坐标系 ← IMU，存储顺序为 q0=w、q1=x、q2=y、q3=z。不可用时回退到厂商欧拉角。
    tf2::Quaternion q_world_from_imu(
        imu_data.quaternion_data1,
        imu_data.quaternion_data2,
        imu_data.quaternion_data3,
        imu_data.quaternion_data0
    );
    if (q_world_from_imu.length2() < 1.0e-12) {
        q_world_from_imu.setRPY(
            imu_data.roll * M_PI / 180.0,
            imu_data.pitch * M_PI / 180.0,
            imu_data.yaw * M_PI / 180.0
        );
    } else {
        q_world_from_imu.normalize();
    }

    tf2::Quaternion q_world_from_base =
        q_world_from_imu * imu_to_base.q_imu_from_base;
    q_world_from_base.normalize();
    g_imu_.orientation.x = q_world_from_base.x();
    g_imu_.orientation.y = q_world_from_base.y();
    g_imu_.orientation.z = q_world_from_base.z();
    g_imu_.orientation.w = q_world_from_base.w();

    const tf2::Vector3 angular_velocity_imu(
        imu_data.angle_x * M_PI / 180.0,
        imu_data.angle_y * M_PI / 180.0,
        imu_data.angle_z * M_PI / 180.0
    );
    const tf2::Vector3 angular_velocity_base =
        imu_to_base.r_base_from_imu * angular_velocity_imu;
    g_imu_.angular_velocity.x = angular_velocity_base.x();
    g_imu_.angular_velocity.y = angular_velocity_base.y();
    g_imu_.angular_velocity.z = angular_velocity_base.z();

    const tf2::Vector3 linear_acceleration_imu(
        imu_data.accel_x,
        imu_data.accel_y,
        imu_data.accel_z
    );
    const tf2::Vector3 linear_acceleration_base =
        imu_to_base.r_base_from_imu * linear_acceleration_imu;
    g_imu_.linear_acceleration.x = linear_acceleration_base.x();
    g_imu_.linear_acceleration.y = linear_acceleration_base.y();
    g_imu_.linear_acceleration.z = linear_acceleration_base.z();

    imu_pub_->publish(g_imu_);
    if (velocity_valid) {
        yesense_imu::msg::YesenseImuVelocity velocity;
        velocity.v_n = imu_data.vel_n;
        velocity.v_e = imu_data.vel_e;
        velocity.v_u = -imu_data.vel_d;
        imu_velocity_pub_->publish(velocity);
    }
    if (!publish_auxiliary_topics_) {
        return;
    }

    // 更新 IMU 姿态。
    geometry_msgs::msg::PoseStamped pose;
    pose.header.frame_id = frame_id_;
    pose.header.stamp = g_imu_.header.stamp;
    pose.pose.position.x = 0.0;
    pose.pose.position.y = 0.0;
    pose.pose.position.z = 0.0;
    pose.pose.orientation.w = g_imu_.orientation.w;
    pose.pose.orientation.x = g_imu_.orientation.x;
    pose.pose.orientation.y = g_imu_.orientation.y;
    pose.pose.orientation.z = g_imu_.orientation.z;

    // 保留的代码示例（当前未启用）：
    // update_position_by_gps(imu_data, pose);
    imu_pose_pub_->publish(pose);

    // 更新 IMU 可视化标记。
    visualization_msgs::msg::Marker marker_info;
    marker_info.header.frame_id = frame_id_;
    marker_info.header.stamp = quadruped_common::system_now();

    // 设置命名空间和编号。
    marker_info.ns = "basic_shapes";
    marker_info.id = 0;

    // 设置标记形状。
    marker_info.type = visualization_msgs::msg::Marker::CUBE;

    // 设置动作为 ADD（添加）。
    marker_info.action = visualization_msgs::msg::Marker::ADD;

    // 设置 IMU 姿态。
    marker_info.pose.position.x = pose.pose.position.x;
    marker_info.pose.position.y = pose.pose.position.y;
    marker_info.pose.position.z = pose.pose.position.z;
    marker_info.pose.orientation.x = g_imu_.orientation.x;
    marker_info.pose.orientation.y = g_imu_.orientation.y;
    marker_info.pose.orientation.z = g_imu_.orientation.z;
    marker_info.pose.orientation.w = g_imu_.orientation.w;

    // 设置尺寸，单位为米。
    marker_info.scale.x = 4.0;
    marker_info.scale.y = 4.0;
    marker_info.scale.z = 3.0;

    // 设置颜色。
    marker_info.color.r = 0.2f;
    marker_info.color.g = 0.2f;
    marker_info.color.b = 0.2f;
    marker_info.color.a = 1.0;

    marker_info.lifetime = rclcpp::Duration::from_seconds(0.0);

    imu_marker_pub_->publish(marker_info);

    // 发布原始传感器数据。
    yesense_imu::msg::YesenseImuAllData raw_data;

    raw_data.temperature = imu_data.imu_temp;

    raw_data.accel.linear.x = imu_data.accel_x;
    raw_data.accel.linear.y = imu_data.accel_y;
    raw_data.accel.linear.z = imu_data.accel_z;

    raw_data.accel.angular.x = imu_data.angle_x;
    raw_data.accel.angular.y = imu_data.angle_y;
    raw_data.accel.angular.z = imu_data.angle_z;

    raw_data.euler_angle.roll = imu_data.roll;
    raw_data.euler_angle.pitch = imu_data.pitch;
    raw_data.euler_angle.yaw = imu_data.yaw;

    raw_data.quaternion.q0 = imu_data.quaternion_data0;
    raw_data.quaternion.q1 = imu_data.quaternion_data1;
    raw_data.quaternion.q2 = imu_data.quaternion_data2;
    raw_data.quaternion.q3 = imu_data.quaternion_data3;

    raw_data.location.longtidue = imu_data.longtidue;
    raw_data.location.latitude = imu_data.latitude;
    raw_data.location.altidue = imu_data.altidue;

    // 保留的代码示例（当前未启用）：
    // raw_data.status.raw_code = imu_data.status;
    raw_data.status.fusion_status = imu_data.status & 0x0f;
    raw_data.status.gnss_status = (imu_data.status >> 4) & 0x0f;

    // GNSS 数据。
    raw_data.gnss.master.utc_time.year = imu_data.gnss.utc_time.year;
    raw_data.gnss.master.utc_time.month = imu_data.gnss.utc_time.month;
    raw_data.gnss.master.utc_time.date = imu_data.gnss.utc_time.date;
    raw_data.gnss.master.utc_time.hour = imu_data.gnss.utc_time.hour;
    raw_data.gnss.master.utc_time.min = imu_data.gnss.utc_time.min;
    raw_data.gnss.master.utc_time.sec = imu_data.gnss.utc_time.sec;
    raw_data.gnss.master.utc_time.ms = imu_data.gnss.utc_time.ms;

    raw_data.gnss.master.location.longtidue = imu_data.gnss.location.lon;
    raw_data.gnss.master.location.latitude = imu_data.gnss.location.lat;
    raw_data.gnss.master.location.altidue = imu_data.gnss.location.alt;

    raw_data.gnss.master.location_error.longtidue = imu_data.gnss.location_error.lon;
    raw_data.gnss.master.location_error.latitude = imu_data.gnss.location_error.lat;
    raw_data.gnss.master.location_error.altidue = imu_data.gnss.location_error.alt;

    raw_data.gnss.master.speed = imu_data.gnss.speed;
    raw_data.gnss.master.yaw = imu_data.gnss.yaw;
    raw_data.gnss.master.status = imu_data.gnss.status;
    raw_data.gnss.master.star_cnt = imu_data.gnss.star_cnt;
    raw_data.gnss.master.p_dop = imu_data.gnss.p_dop;
    raw_data.gnss.master.site_id = imu_data.gnss.site_id;

    raw_data.gnss.slave.dual_ant_yaw = imu_data.gnss_slave.dual_ant_yaw;
    raw_data.gnss.slave.dual_ant_yaw_error = imu_data.gnss_slave.dual_ant_yaw_error;
    raw_data.gnss.slave.dual_ant_baseline_len = imu_data.gnss_slave.dual_ant_baseline_len;

    for (std::map<uint32_t, std::string>::iterator inter = gsp_raw.begin();
         inter != gsp_raw.end();
         inter++)
    {
        raw_data.gps.raw_data.push_back(inter->second);
    }

    imu_data_pub_->publish(raw_data);
    imu_all_data_pub_->publish(raw_data);
    yesense_imu::msg::YesenseImuSensorData sensor_data;
    sensor_data.temperature = raw_data.temperature;
    sensor_data.sample_timestamp = raw_data.sample_timestamp;
    sensor_data.sync_timestamp = raw_data.sync_timestamp;
    sensor_data.accel = raw_data.accel;
    sensor_data.quaternion = raw_data.quaternion;
    sensor_data.euler_angle = raw_data.euler_angle;
    sensor_data.location = raw_data.location;
    imu_sensor_data_pub_->publish(sensor_data);

    imu_gps_data_pub_->publish(raw_data.gps);
    imu_gnss_data_pub_->publish(raw_data.gnss);
    imu_status_pub_->publish(raw_data.status);

    // 发布路径。
    static nav_msgs::msg::Path paths;
    paths.header.frame_id = frame_id_;
    paths.header.stamp = quadruped_common::system_now();
    paths.poses.push_back(pose);
    constexpr std::size_t kMaximumPathLength = 1000U;
    if (paths.poses.size() > kMaximumPathLength) {
        paths.poses.erase(paths.poses.begin(),
                         paths.poses.begin() +
                             (paths.poses.size() - kMaximumPathLength));
    }
    imu_path_pub_->publish(paths);
}

}

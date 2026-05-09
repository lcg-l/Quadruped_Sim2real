/*
 * 电机反馈测试程序：测试电机状态反馈功能。
 * 循环获取所有电机的位置、速度和力矩信息并打印。
 * 用于验证电机通信和状态读取是否正常。
 */

#include "ros/ros.h"
#ifndef RELEASE
#include "robot.h"
#else
#include "livelybot_serial/hardware/robot.h"
#endif
#include <iostream>
#include <thread>
#include <condition_variable>
#include "std_msgs/Float32MultiArray.h"

int main(int argc, char **argv)
{
    ros::init(argc, argv, "test_motor_feedback");  // 初始化 ROS 节点
    ros::NodeHandle n;
    ros::Rate r(300);  // 设置循环频率为 300Hz
    livelybot_serial::robot rb;  // 创建机器人对象
    //rb.set_motor_runzero();     // 电机上电自动回零（可选）
    ROS_INFO("\033[1;32mSTART\033[0m");  // 打印启动信息


    // ========================== singlethread send ===================== 
    ROS_INFO("motor num %ld" ,rb.Motors.size());  // 打印电机数量

    rb.send_get_motor_state_cmd();  // 发送获取电机状态命令
    while (ros::ok())  // 主循环
    {
        rb.detect_motor_limit();  // 检测电机限位
        for (motor *m : rb.Motors)  // 遍历所有电机
        {
            auto motor_state = m->get_current_motor_state();  // 获取电机状态
            ROS_INFO("motor:%d, position:%f, velocity:%f, torque:%f", motor_state->ID, motor_state->position, motor_state->velocity, motor_state->torque);  // 打印电机状态
        }
        rb.motor_send_2();  // 发送电机命令
        ros::spinOnce();  // 处理 ROS 回调
        r.sleep();  // 休眠以控制循环频率
    }
    
    return 0;
}
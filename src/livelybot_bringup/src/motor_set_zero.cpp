/**
 * @file motor_set_zero.cpp
 * @brief ROS节点演示：将电机零位重置并持续读取电机状态。
 *
 * 该程序初始化ROS节点，创建机器人对象，并在启动时调用零位重置。
 * 之后进入循环，不断读取当前电机状态并通过串口发送数据。
 */

#include "ros/ros.h"  // ROS核心头文件
#ifndef RELEASE
#include "robot.h"  // 调试模式下使用本地robot头文件
#else
#include "livelybot_serial/hardware/robot.h"  // 发布模式下使用安装包中的头文件
#endif
#include <iostream>  // 标准输入输出
#include <thread>  // 线程库
#include <condition_variable>  // 条件变量

/**
 * @brief 主函数，程序入口点。
 *
 * 初始化ROS节点，创建robot对象，调用零位重置，然后进入循环读取电机状态。
 *
 * @param argc 命令行参数数量
 * @param argv 命令行参数数组
 * @return 退出状态码
 */
int main(int argc, char **argv)
{
    ros::init(argc, argv, "test_reset_zero");  // 初始化ROS节点，名称为"test_reset_zero"
    ros::NodeHandle n;  // 创建节点句柄，用于与ROS通信
    ros::Rate r(100);  // 设置循环频率为100Hz
    livelybot_serial::robot rb;  // 创建机器人对象

    ROS_INFO("\033[1;32mSTART\033[0m");  // 输出启动信息，带绿色前缀
    // ========================== singlethread send =====================
    rb.set_reset_zero();  // 重置所有电机的零位
    // rb.set_reset_zero({0, 1, 3, 4});  // 指定电机重置零位，参数是 Motors 向量的索引

    ros::Duration(1.5).sleep();  // 延时1.5秒，方便查看执行结果，可根据需要去掉
    while (ros::ok())  // ROS主循环，节点持续运行直到退出
    {
        int num = 0;  // 当前电机索引
        for (motor *m : rb.Motors)  // 遍历所有电机对象
        {
            printf("Motrs[%02d]: pos %f, vel %f, tqe %f\n", num++, m->get_current_motor_state()->position, m->get_current_motor_state()->velocity, m->get_current_motor_state()->torque);
            rb.send_get_motor_state_cmd();  // 发送请求获取电机状态的命令
        }
        rb.motor_send_2();  // 将所有命令一起发送给电机

        ros::spinOnce();  // 处理ROS回调
        r.sleep();  // 按照设定频率休眠
    }

    return 0;  // 返回成功
}

/**
 * @file motor_set_zero.cpp
 * @brief ROS节点演示：将电机零位重置并持续读取电机状态。
 *
 * 该程序初始化ROS节点，创建机器人对象，并在启动时调用零位重置。
 * 之后进入循环，不断读取当前电机状态并通过串口发送数据。
 */

#include <quadruped_common/parameters.h>  // ROS核心头文件
#include "livelybot_serial/hardware/robot.h"  // 调试模式下使用本地robot头文件

#include <cmath>
#include <condition_variable>  // 条件变量
#include <cstdlib>
#include <iostream>  // 标准输入输出
#include <limits>
#include <string>
#include <thread>  // 线程库
#include <vector>

/**
 * @brief 主函数，程序入口点。
 *
 * 初始化ROS节点，创建robot对象，调用零位重置，然后进入循环读取电机状态。
 *
 * @param argc 命令行参数数量
 * @param argv 命令行参数数组
 * @return 退出状态码
 */
namespace
{

bool parseMotorIndex(const std::string& text, int& motor_index)
{
    char* end = nullptr;
    const long value = std::strtol(text.c_str(), &end, 10);
    if (end == text.c_str() || *end != '\0' ||
        value < std::numeric_limits<int>::min() ||
        value > std::numeric_limits<int>::max()) {
        return false;
    }
    motor_index = static_cast<int>(value);
    return true;
}

}  // 命名空间结束。

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<rclcpp::Node>("motor_set_zero");
    auto nh_private = node;
    rclcpp::WallRate r(100);  // 设置循环频率为100Hz

    int motor_index = -1;
    quadruped_common::param(nh_private, "motor_index", motor_index, -1);

    std::vector<std::string> args;
    args = rclcpp::remove_ros_arguments(argc, argv);
    if (args.size() > 2) {
        RCLCPP_ERROR(rclcpp::get_logger("livelybot_bringup"), "Usage: motor_set_zero [motor_index], motor_index=-1 means all motors");
        return 1;
    }
    if (args.size() == 2 && !parseMotorIndex(args[1], motor_index)) {
        RCLCPP_ERROR(rclcpp::get_logger("livelybot_bringup"), "Invalid motor_index '%s'; expected integer -1 or 0..11", args[1].c_str());
        return 1;
    }

    livelybot_serial::robot rb(node);  // 创建机器人对象

    const std::size_t motor_count = rb.motor_count();
    std::vector<livelybot_serial::motor_feedback_snapshot> snapshots;
    if (motor_count == 0U || !rb.get_motor_feedback_snapshots(snapshots) ||
        snapshots.size() != motor_count) {
        RCLCPP_ERROR(rclcpp::get_logger("livelybot_bringup"), "Motor topology is not ready; refusing to reset zero: %s",
                  rb.last_error().c_str());
        return 1;
    }

    if (motor_index >= static_cast<int>(motor_count)) {
        RCLCPP_ERROR(rclcpp::get_logger("livelybot_bringup"), "motor_index %d out of range, valid range is -1 or 0..%zu",
                  motor_index, motor_count - 1U);
        return 1;
    }
    if (motor_index < -1) {
        RCLCPP_ERROR(rclcpp::get_logger("livelybot_bringup"), "motor_index %d out of range, valid range is -1 or 0..%zu",
                  motor_index, motor_count - 1U);
        return 1;
    }

    RCLCPP_INFO(rclcpp::get_logger("livelybot_bringup"), "\033[1;32mSTART\033[0m");  // 输出启动信息，带绿色前缀；此处为单线程发送入口。
    if (motor_index == -1) {
        RCLCPP_INFO(rclcpp::get_logger("livelybot_bringup"), "Resetting zero position for all %zu motors", motor_count);
        rb.set_reset_zero();  // 重置所有电机的零位
    } else {
        RCLCPP_INFO(rclcpp::get_logger("livelybot_bringup"), "Resetting zero position for motor_index=%d only", motor_index);
        rb.set_reset_zero({motor_index});  // 参数是 Motors 向量的 0-based 索引
    }

    rclcpp::sleep_for(std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::duration<double>(1.5)));  // 延时1.5秒，方便查看执行结果，可根据需要去掉
    while (rclcpp::ok())  // ROS主循环，节点持续运行直到退出
    {
        if (!rb.get_motor_feedback_snapshots(snapshots))
        {
            RCLCPP_WARN_THROTTLE(rclcpp::get_logger("livelybot_bringup"), quadruped_common::steady_clock(), 1000, "Motor feedback snapshot is temporarily unavailable");
            r.sleep();
            continue;
        }

        for (const livelybot_serial::motor_feedback_snapshot& snapshot : snapshots)
        {
            const motor_back_t& state = snapshot.state;
            const bool has_state = state.time > 0.0 &&
                std::isfinite(state.position) &&
                std::isfinite(state.velocity) &&
                std::isfinite(state.torque) &&
                std::fabs(state.position - 999.0f) > 1e-3f &&
                state.position > -900.0f;
            if (has_state) {
                printf("Motrs[%02zu]: pos %f, vel %f, tqe %f\n",
                       snapshot.index, state.position, state.velocity, state.torque);
            } else {
                printf("Motrs[%02zu]: feedback unavailable/stale\n", snapshot.index);
            }
            rb.send_get_motor_state_cmd();  // 发送请求获取电机状态的命令
        }
        rb.motor_send_2();  // 将所有命令一起发送给电机

        rclcpp::spin_some(node);  // 处理ROS回调
        r.sleep();  // 按照设定频率休眠
    }

    return 0;  // 返回成功
}

/* 只读电机反馈工具：输出固件版本，并周期性刷新电机状态。 */

#include <quadruped_common/parameters.h>
#include "livelybot_serial/hardware/robot.h"


#include <algorithm>
#include <cmath>
#include <string>
#include <thread>
#include <vector>

namespace
{

using MotorSnapshot = livelybot_serial::motor_feedback_snapshot;

bool versionReceived(const cdc_rx_motor_version_s& version)
{
    return version.id != 0 && (version.major != 0 || version.minor != 0 || version.patch != 0);
}

bool stateReceived(const motor_back_t& state)
{
    if (state.time <= 0.0) {
        return false;
    }

    if (!std::isfinite(state.position) ||
        !std::isfinite(state.velocity) ||
        !std::isfinite(state.torque)) {
        return false;
    }

    return std::fabs(state.position - 999.0f) > 1e-3f && state.position > -900.0f;
}

bool collectSnapshots(livelybot_serial::robot& rb,
                      std::vector<MotorSnapshot>& snapshots)
{
    if (!rb.get_motor_feedback_snapshots(snapshots)) {
        snapshots.clear();
        return false;
    }
    return true;
}

int countVersions(const std::vector<MotorSnapshot>& snapshots)
{
    return std::count_if(snapshots.begin(), snapshots.end(), [](const MotorSnapshot& snapshot) {
        return versionReceived(snapshot.version);
    });
}

int countStates(const std::vector<MotorSnapshot>& snapshots)
{
    return std::count_if(snapshots.begin(), snapshots.end(), [](const MotorSnapshot& snapshot) {
        return stateReceived(snapshot.state);
    });
}

void printVersions(const std::vector<MotorSnapshot>& snapshots)
{
    RCLCPP_INFO(rclcpp::get_logger("livelybot_bringup"), "\033[1;33m========== Motor Versions ==========\033[0m");
    int index = 0;
    for (const MotorSnapshot& snapshot : snapshots) {
        const char* status = versionReceived(snapshot.version) ? "ok" : "missing";
        RCLCPP_INFO(rclcpp::get_logger("livelybot_bringup"), "[%02d] %-8s board:%d port:%d id:%d version:%d.%d.%d %s",
                 index++,
                 snapshot.name.c_str(),
                 snapshot.canboard,
                 snapshot.canport,
                 snapshot.id,
                 snapshot.version.major,
                 snapshot.version.minor,
                 snapshot.version.patch,
                 status);
    }
    RCLCPP_INFO(rclcpp::get_logger("livelybot_bringup"), "\033[1;33m====================================\033[0m");
}

void printStates(const std::vector<MotorSnapshot>& snapshots)
{
    RCLCPP_INFO(rclcpp::get_logger("livelybot_bringup"), "\033[1;36m========== Motor Feedback ==========\033[0m");
    int index = 0;
    for (const MotorSnapshot& snapshot : snapshots) {
        if (!stateReceived(snapshot.state)) {
            RCLCPP_WARN(rclcpp::get_logger("livelybot_bringup"), "[%02d] %-8s board:%d port:%d id:%d feedback unavailable/stale",
                     index++, snapshot.name.c_str(), snapshot.canboard,
                     snapshot.canport, snapshot.id);
            continue;
        }
        const double age_ms = std::max(
            0.0, quadruped_common::system_now().seconds() - snapshot.state.time) * 1000.0;
        // MODE_MOTOR_STATE2 包含 mode/fault；观察到的字节仅是诊断证据，不能证明其固件语义。
        RCLCPP_INFO(rclcpp::get_logger("livelybot_bringup"), "[%02d] %-8s board:%d port:%d id:%d mode:0x%02X fault:0x%02X pos:% .6f vel:% .6f tqe:% .6f age_ms:%7.1f %s",
                 index++,
                 snapshot.name.c_str(),
                 snapshot.canboard,
                 snapshot.canport,
                 snapshot.state.ID,
                 static_cast<unsigned int>(snapshot.state.mode),
                 static_cast<unsigned int>(snapshot.state.fault),
                 snapshot.state.position,
                 snapshot.state.velocity,
                 snapshot.state.torque,
                 age_ms,
                 "ok");
    }
    RCLCPP_INFO(rclcpp::get_logger("livelybot_bringup"), "\033[1;36m====================================\033[0m");
}

void waitForVersions(livelybot_serial::robot& rb, size_t expected, double timeout_s)
{
    const rclcpp::Time deadline = quadruped_common::system_now() + rclcpp::Duration::from_seconds(timeout_s);
    int last_count = -1;

    while (rclcpp::ok() && quadruped_common::system_now() < deadline) {
        rb.send_get_motor_version_cmd();
        rclcpp::sleep_for(std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::duration<double>(0.1)));


        std::vector<MotorSnapshot> snapshots;
        if (!collectSnapshots(rb, snapshots)) {
            RCLCPP_WARN_THROTTLE(rclcpp::get_logger("livelybot_bringup"), quadruped_common::steady_clock(), 1000, "Motor version snapshot is temporarily unavailable");
            continue;
        }
        const int count = countVersions(snapshots);
        if (count != last_count) {
            RCLCPP_INFO(rclcpp::get_logger("livelybot_bringup"), "Motor version responses: %d/%zu", count, expected);
            last_count = count;
        }
        if (static_cast<size_t>(count) == expected) {
            return;
        }
    }
}

void waitForStates(livelybot_serial::robot& rb, size_t expected, double timeout_s)
{
    const rclcpp::Time deadline = quadruped_common::system_now() + rclcpp::Duration::from_seconds(timeout_s);
    int last_count = -1;

    while (rclcpp::ok() && quadruped_common::system_now() < deadline) {
        rb.send_get_motor_state_cmd();
        rclcpp::sleep_for(std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::duration<double>(0.05)));


        std::vector<MotorSnapshot> snapshots;
        if (!collectSnapshots(rb, snapshots)) {
            RCLCPP_WARN_THROTTLE(rclcpp::get_logger("livelybot_bringup"), quadruped_common::steady_clock(), 1000, "Motor state snapshot is temporarily unavailable");
            continue;
        }
        const int count = countStates(snapshots);
        if (count != last_count) {
            RCLCPP_INFO(rclcpp::get_logger("livelybot_bringup"), "Motor state responses: %d/%zu", count, expected);
            last_count = count;
        }
        if (static_cast<size_t>(count) == expected) {
            return;
        }
    }
}

}  // 命名空间结束。

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<rclcpp::Node>("motor_feedback");
    auto private_nh = node;

    double print_rate_hz = 2.0;
    double query_rate_hz = 50.0;
    double startup_timeout_s = 3.0;
    bool once = false;
    quadruped_common::param(private_nh, "print_rate_hz", print_rate_hz, print_rate_hz);
    quadruped_common::param(private_nh, "query_rate_hz", query_rate_hz, query_rate_hz);
    quadruped_common::param(private_nh, "startup_timeout_s", startup_timeout_s, startup_timeout_s);
    quadruped_common::param(private_nh, "once", once, once);

    print_rate_hz = std::max(0.2, print_rate_hz);
    query_rate_hz = std::max(1.0, query_rate_hz);
    startup_timeout_s = std::max(0.1, startup_timeout_s);

    // 反馈工具只读；正常释放线程和串口，但不在退出时向电机发送停止帧。
    livelybot_serial::robot rb(node, false);
    const size_t motor_count = rb.motor_count();
    if (motor_count == 0U) {
        RCLCPP_ERROR(rclcpp::get_logger("livelybot_bringup"), "Motor topology is not ready: %s", rb.last_error().c_str());
        return 1;
    }
    RCLCPP_INFO(rclcpp::get_logger("livelybot_bringup"), "\033[1;32mMotor feedback started. motors:%zu query_rate:%.1fHz print_rate:%.1fHz\033[0m",
             motor_count, query_rate_hz, print_rate_hz);

    waitForVersions(rb, motor_count, startup_timeout_s);
    std::vector<MotorSnapshot> snapshots;
    if (!collectSnapshots(rb, snapshots)) {
        RCLCPP_ERROR(rclcpp::get_logger("livelybot_bringup"), "Unable to read motor version snapshots");
        return 1;
    }
    const int version_count = countVersions(snapshots);
    if (static_cast<size_t>(version_count) != motor_count) {
        RCLCPP_WARN(rclcpp::get_logger("livelybot_bringup"), "Only received motor versions from %d/%zu motors", version_count, motor_count);
    }
    printVersions(snapshots);

    waitForStates(rb, motor_count, startup_timeout_s);
    if (!collectSnapshots(rb, snapshots)) {
        RCLCPP_ERROR(rclcpp::get_logger("livelybot_bringup"), "Unable to read motor state snapshots");
        return 1;
    }
    const int state_count = countStates(snapshots);
    if (static_cast<size_t>(state_count) != motor_count) {
        RCLCPP_WARN(rclcpp::get_logger("livelybot_bringup"), "Only received motor states from %d/%zu motors. Check /dev/ttyACM order, permissions, power, and CAN wiring.",
                 state_count, motor_count);
    }
    printStates(snapshots);

    rclcpp::WallRate query_rate(query_rate_hz);
    const auto print_period = rclcpp::Duration::from_seconds(1.0 / print_rate_hz);
    rclcpp::Time next_print = quadruped_common::system_now() + print_period;

    while (rclcpp::ok()) {
        rb.send_get_motor_state_cmd();
        rclcpp::spin_some(node);

        const rclcpp::Time now = quadruped_common::system_now();
        if (now >= next_print) {
            if (collectSnapshots(rb, snapshots)) {
                printStates(snapshots);
            } else {
                RCLCPP_WARN_THROTTLE(rclcpp::get_logger("livelybot_bringup"), quadruped_common::steady_clock(), 1000, "Motor state snapshot is temporarily unavailable");
            }
            next_print = now + print_period;

            if (once) {
                break;
            }
        }

        query_rate.sleep();
    }

    return 0;
}

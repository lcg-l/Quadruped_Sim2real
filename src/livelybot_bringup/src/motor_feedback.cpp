/*
 * Read-only motor feedback utility.
 * Prints motor firmware versions and periodically refreshes motor states.
 */

#include "ros/ros.h"
#ifndef RELEASE
#include "robot.h"
#else
#include "livelybot_serial/hardware/robot.h"
#endif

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
    ROS_INFO("\033[1;33m========== Motor Versions ==========\033[0m");
    int index = 0;
    for (const MotorSnapshot& snapshot : snapshots) {
        const char* status = versionReceived(snapshot.version) ? "ok" : "missing";
        ROS_INFO("[%02d] %-8s board:%d port:%d id:%d version:%d.%d.%d %s",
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
    ROS_INFO("\033[1;33m====================================\033[0m");
}

void printStates(const std::vector<MotorSnapshot>& snapshots)
{
    ROS_INFO("\033[1;36m========== Motor Feedback ==========\033[0m");
    int index = 0;
    for (const MotorSnapshot& snapshot : snapshots) {
        if (!stateReceived(snapshot.state)) {
            ROS_WARN("[%02d] %-8s board:%d port:%d id:%d feedback unavailable/stale",
                     index++, snapshot.name.c_str(), snapshot.canboard,
                     snapshot.canport, snapshot.id);
            continue;
        }
        const double age_ms = std::max(
            0.0, ros::Time::now().toSec() - snapshot.state.time) * 1000.0;
        // MODE_MOTOR_STATE2 carries mode/fault; these observed bytes are
        // diagnostic evidence, not proof of their firmware semantics.
        ROS_INFO("[%02d] %-8s board:%d port:%d id:%d mode:0x%02X fault:0x%02X pos:% .6f vel:% .6f tqe:% .6f age_ms:%7.1f %s",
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
    ROS_INFO("\033[1;36m====================================\033[0m");
}

void waitForVersions(livelybot_serial::robot& rb, size_t expected, double timeout_s)
{
    const ros::Time deadline = ros::Time::now() + ros::Duration(timeout_s);
    int last_count = -1;

    while (ros::ok() && ros::Time::now() < deadline) {
        rb.send_get_motor_version_cmd();
        ros::Duration(0.1).sleep();
        ros::spinOnce();

        std::vector<MotorSnapshot> snapshots;
        if (!collectSnapshots(rb, snapshots)) {
            ROS_WARN_THROTTLE(1.0, "Motor version snapshot is temporarily unavailable");
            continue;
        }
        const int count = countVersions(snapshots);
        if (count != last_count) {
            ROS_INFO("Motor version responses: %d/%zu", count, expected);
            last_count = count;
        }
        if (static_cast<size_t>(count) == expected) {
            return;
        }
    }
}

void waitForStates(livelybot_serial::robot& rb, size_t expected, double timeout_s)
{
    const ros::Time deadline = ros::Time::now() + ros::Duration(timeout_s);
    int last_count = -1;

    while (ros::ok() && ros::Time::now() < deadline) {
        rb.send_get_motor_state_cmd();
        ros::Duration(0.05).sleep();
        ros::spinOnce();

        std::vector<MotorSnapshot> snapshots;
        if (!collectSnapshots(rb, snapshots)) {
            ROS_WARN_THROTTLE(1.0, "Motor state snapshot is temporarily unavailable");
            continue;
        }
        const int count = countStates(snapshots);
        if (count != last_count) {
            ROS_INFO("Motor state responses: %d/%zu", count, expected);
            last_count = count;
        }
        if (static_cast<size_t>(count) == expected) {
            return;
        }
    }
}

}  // namespace

int main(int argc, char** argv)
{
    ros::init(argc, argv, "motor_feedback");
    ros::NodeHandle private_nh("~");

    double print_rate_hz = 2.0;
    double query_rate_hz = 50.0;
    double startup_timeout_s = 3.0;
    bool once = false;
    private_nh.param("print_rate_hz", print_rate_hz, print_rate_hz);
    private_nh.param("query_rate_hz", query_rate_hz, query_rate_hz);
    private_nh.param("startup_timeout_s", startup_timeout_s, startup_timeout_s);
    private_nh.param("once", once, once);

    print_rate_hz = std::max(0.2, print_rate_hz);
    query_rate_hz = std::max(1.0, query_rate_hz);
    startup_timeout_s = std::max(0.1, startup_timeout_s);

    // robot::~robot() sends reset commands. Feedback must stay read-only,
    // so intentionally do not delete this object on process exit.
    auto* rb_ptr = new livelybot_serial::robot();
    livelybot_serial::robot& rb = *rb_ptr;
    const size_t motor_count = rb.motor_count();
    if (motor_count == 0U) {
        ROS_ERROR("Motor topology is not ready: %s", rb.last_error().c_str());
        return 1;
    }
    ROS_INFO("\033[1;32mMotor feedback started. motors:%zu query_rate:%.1fHz print_rate:%.1fHz\033[0m",
             motor_count, query_rate_hz, print_rate_hz);

    waitForVersions(rb, motor_count, startup_timeout_s);
    std::vector<MotorSnapshot> snapshots;
    if (!collectSnapshots(rb, snapshots)) {
        ROS_ERROR("Unable to read motor version snapshots");
        return 1;
    }
    const int version_count = countVersions(snapshots);
    if (static_cast<size_t>(version_count) != motor_count) {
        ROS_WARN("Only received motor versions from %d/%zu motors", version_count, motor_count);
    }
    printVersions(snapshots);

    waitForStates(rb, motor_count, startup_timeout_s);
    if (!collectSnapshots(rb, snapshots)) {
        ROS_ERROR("Unable to read motor state snapshots");
        return 1;
    }
    const int state_count = countStates(snapshots);
    if (static_cast<size_t>(state_count) != motor_count) {
        ROS_WARN("Only received motor states from %d/%zu motors. Check /dev/ttyACM order, permissions, power, and CAN wiring.",
                 state_count, motor_count);
    }
    printStates(snapshots);

    ros::Rate query_rate(query_rate_hz);
    const ros::Duration print_period(1.0 / print_rate_hz);
    ros::Time next_print = ros::Time::now() + print_period;

    while (ros::ok()) {
        rb.send_get_motor_state_cmd();
        ros::spinOnce();

        const ros::Time now = ros::Time::now();
        if (now >= next_print) {
            if (collectSnapshots(rb, snapshots)) {
                printStates(snapshots);
            } else {
                ROS_WARN_THROTTLE(1.0, "Motor state snapshot is temporarily unavailable");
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

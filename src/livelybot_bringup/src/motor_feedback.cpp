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

struct MotorSnapshot
{
    motor* handle;
    motor_back_t* state;
    cdc_rx_motor_version_s version;
    bool has_version;
    bool has_state;
    double age_s;
};

bool versionReceived(const cdc_rx_motor_version_s& version)
{
    return version.id != 0 && (version.major != 0 || version.minor != 0 || version.patch != 0);
}

bool stateReceived(const motor_back_t* state)
{
    if (state == nullptr || state->time <= 0.0) {
        return false;
    }

    if (!std::isfinite(state->position) ||
        !std::isfinite(state->velocity) ||
        !std::isfinite(state->torque)) {
        return false;
    }

    return std::fabs(state->position - 999.0f) > 1e-3f && state->position > -900.0f;
}

std::vector<MotorSnapshot> collectSnapshots(livelybot_serial::robot& rb)
{
    std::vector<MotorSnapshot> snapshots;
    snapshots.reserve(rb.Motors.size());

    const double now = ros::Time::now().toSec();
    for (motor* m : rb.Motors) {
        motor_back_t* state = m->get_current_motor_state();
        const auto version = m->get_version();
        const bool has_state = stateReceived(state);
        const double age = has_state ? std::max(0.0, now - state->time) : -1.0;
        snapshots.push_back({m, state, version, versionReceived(version), has_state, age});
    }

    return snapshots;
}

int countVersions(const std::vector<MotorSnapshot>& snapshots)
{
    return std::count_if(snapshots.begin(), snapshots.end(), [](const MotorSnapshot& snapshot) {
        return snapshot.has_version;
    });
}

int countStates(const std::vector<MotorSnapshot>& snapshots)
{
    return std::count_if(snapshots.begin(), snapshots.end(), [](const MotorSnapshot& snapshot) {
        return snapshot.has_state;
    });
}

void printVersions(const std::vector<MotorSnapshot>& snapshots)
{
    ROS_INFO("\033[1;33m========== Motor Versions ==========\033[0m");
    int index = 0;
    for (const MotorSnapshot& snapshot : snapshots) {
        const char* status = snapshot.has_version ? "ok" : "missing";
        ROS_INFO("[%02d] %-8s board:%d port:%d id:%d version:%d.%d.%d %s",
                 index++,
                 snapshot.handle->get_motor_name().c_str(),
                 snapshot.handle->get_motor_belong_canboard(),
                 snapshot.handle->get_motor_belong_canport(),
                 snapshot.handle->get_motor_id(),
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
        const char* status = snapshot.has_state ? "ok" : "stale";
        const double age_ms = snapshot.has_state ? snapshot.age_s * 1000.0 : -1.0;
        ROS_INFO("[%02d] %-8s board:%d port:%d id:%d pos:% .6f vel:% .6f tqe:% .6f age_ms:%7.1f %s",
                 index++,
                 snapshot.handle->get_motor_name().c_str(),
                 snapshot.handle->get_motor_belong_canboard(),
                 snapshot.handle->get_motor_belong_canport(),
                 snapshot.state ? snapshot.state->ID : -1,
                 snapshot.state ? snapshot.state->position : 0.0,
                 snapshot.state ? snapshot.state->velocity : 0.0,
                 snapshot.state ? snapshot.state->torque : 0.0,
                 age_ms,
                 status);
    }
    ROS_INFO("\033[1;36m====================================\033[0m");
}

void waitForVersions(livelybot_serial::robot& rb, double timeout_s)
{
    const size_t expected = rb.Motors.size();
    const ros::Time deadline = ros::Time::now() + ros::Duration(timeout_s);
    int last_count = -1;

    while (ros::ok() && ros::Time::now() < deadline) {
        rb.send_get_motor_version_cmd();
        ros::Duration(0.1).sleep();
        ros::spinOnce();

        const auto snapshots = collectSnapshots(rb);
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

void waitForStates(livelybot_serial::robot& rb, double timeout_s)
{
    const size_t expected = rb.Motors.size();
    const ros::Time deadline = ros::Time::now() + ros::Duration(timeout_s);
    int last_count = -1;

    while (ros::ok() && ros::Time::now() < deadline) {
        rb.send_get_motor_state_cmd();
        ros::Duration(0.05).sleep();
        ros::spinOnce();

        const auto snapshots = collectSnapshots(rb);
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
    ROS_INFO("\033[1;32mMotor feedback started. motors:%zu query_rate:%.1fHz print_rate:%.1fHz\033[0m",
             rb.Motors.size(), query_rate_hz, print_rate_hz);

    waitForVersions(rb, startup_timeout_s);
    auto snapshots = collectSnapshots(rb);
    const int version_count = countVersions(snapshots);
    if (static_cast<size_t>(version_count) != rb.Motors.size()) {
        ROS_WARN("Only received motor versions from %d/%zu motors", version_count, rb.Motors.size());
    }
    printVersions(snapshots);

    waitForStates(rb, startup_timeout_s);
    snapshots = collectSnapshots(rb);
    const int state_count = countStates(snapshots);
    if (static_cast<size_t>(state_count) != rb.Motors.size()) {
        ROS_WARN("Only received motor states from %d/%zu motors. Check /dev/ttyACM order, permissions, power, and CAN wiring.",
                 state_count, rb.Motors.size());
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
            snapshots = collectSnapshots(rb);
            printStates(snapshots);
            next_print = now + print_period;

            if (once) {
                break;
            }
        }

        query_rate.sleep();
    }

    return 0;
}

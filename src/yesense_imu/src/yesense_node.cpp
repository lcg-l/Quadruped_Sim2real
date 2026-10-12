#include "yesense_driver.h"

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    auto node = std::make_shared<rclcpp::Node>("yesense_imu_node");
    int result = 0;
    try {
        yesense::YesenseDriver driver(node);
        driver.run();
    } catch (const std::exception& error) {
        RCLCPP_ERROR(node->get_logger(), "IMU driver failed: %s", error.what());
        result = 1;
    }
    rclcpp::shutdown();
    return result;
}

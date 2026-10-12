#include <gtest/gtest.h>
#include <quadruped_common/parameters.h>

TEST(StartupParameters, NodeLocalOverridesAreTypedAndReadOnly) {
    if (!rclcpp::ok()) rclcpp::init(0, nullptr);
    rclcpp::NodeOptions options;
    options.parameter_overrides({rclcpp::Parameter("robot.id", 7),
                                rclcpp::Parameter("direction", std::vector<int64_t>{1, -1}),
                                rclcpp::Parameter("gain", 2.5)});
    auto node = std::make_shared<rclcpp::Node>("parameter_test", options);
    int id = 0;
    EXPECT_TRUE(quadruped_common::get_param(node, "robot/id", id));
    EXPECT_EQ(7, id);
    float limit = 0;
    EXPECT_TRUE(quadruped_common::get_param(node, "robot/id", limit));
    EXPECT_FLOAT_EQ(7.0F, limit);
    EXPECT_FALSE(node->set_parameter(rclcpp::Parameter("robot.id", 8)).successful);
    std::vector<int> directions;
    ASSERT_TRUE(quadruped_common::get_param(node, "direction", directions));
    EXPECT_EQ((std::vector<int>{1, -1}), directions);
    float gain = 0;
    EXPECT_TRUE(quadruped_common::get_param(node, "gain", gain));
    EXPECT_FLOAT_EQ(2.5F, gain);
    bool enabled = true;
    quadruped_common::param(node, "enabled", enabled, false);
    EXPECT_FALSE(enabled);
    EXPECT_FALSE(node->set_parameter(rclcpp::Parameter("enabled", true)).successful);
    auto other = std::make_shared<rclcpp::Node>("other_parameter_test");
    EXPECT_FALSE(quadruped_common::get_param(other, "robot/id", id));
    int wrong_type = 0;
    EXPECT_THROW(quadruped_common::get_param(node, "gain", wrong_type), rclcpp::ParameterTypeException);
}

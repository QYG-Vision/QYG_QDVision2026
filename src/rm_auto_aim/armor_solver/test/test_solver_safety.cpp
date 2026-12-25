#include "armor_solver/armor_solver.hpp"

#include <gtest/gtest.h>

namespace qd::auto_aim {
namespace {

TEST(SolverSafety, stationary_target_keeps_level_zero_and_disabled_ballistics_veto_advice) {
    rclcpp::init(0, nullptr);
    FYT_REGISTER_LOGGER("armor_solver", "/tmp/qd_solver_safety_test", ERROR);
    auto node = std::make_shared<rclcpp::Node>("solver_safety_test");
    node->declare_parameter("gimble_frame", "gimbal_link");
    Solver solver(node);
    node->set_parameter(rclcpp::Parameter("solver.use_armor_top", true));
    node->set_parameter(rclcpp::Parameter("solver.use_ballistic_compensation", false));
    solver.update_bullet_speed(15.0);
    auto buffer = std::make_shared<tf2_ros::Buffer>(node->get_clock());
    geometry_msgs::msg::TransformStamped pose;
    pose.header.frame_id = "odom";
    pose.header.stamp = node->now();
    pose.child_frame_id = "gimbal_link";
    pose.transform.rotation.w = 1.0;
    ASSERT_TRUE(buffer->setTransform(pose, "test", false));
    rm_interfaces::msg::Target target;
    target.header = pose.header;
    target.position_armor.x = 2.0;
    target.tracking = true;
    for (int i = 0; i < 3; ++i) {
        const auto cmd = solver.solve(target, node->now(), buffer);
        EXPECT_EQ(solver.get_top_level(), 0);
        EXPECT_DOUBLE_EQ(cmd.target_v_yaw, 0.0);
        EXPECT_FALSE(cmd.fire_advice);
    }
    rclcpp::shutdown();
}

} // namespace
} // namespace qd::auto_aim

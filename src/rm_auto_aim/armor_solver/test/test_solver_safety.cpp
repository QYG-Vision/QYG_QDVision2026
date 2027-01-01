#include "armor_solver/armor_solver.hpp"
#include "armor_solver/fire_advice_guard.hpp"
#include "rm_interfaces/msg/tracking_debug.hpp"

#include <gtest/gtest.h>
#include <limits>

namespace qd::auto_aim {
namespace {

using Debug = rm_interfaces::msg::TrackingDebug;
using Clock = FireAdviceGuard::Clock;

class AdviceGuardTest: public ::testing::Test {
protected:
    FireAdviceGuard guard;
    rm_interfaces::msg::SerialReceiveData feedback;
    rm_interfaces::msg::GimbalCmd cmd;
    const Clock::time_point received = Clock::now();
    const rclcpp::Time now{10, 0, RCL_ROS_TIME};
    builtin_interfaces::msg::Time image = now;
    builtin_interfaces::msg::Time pose = now;

    void SetUp() override {
        cmd.distance = 2.0;
        cmd.bullet_speed = 15.0;
        feedback.header.stamp = now;
        feedback.bullet_speed = cmd.bullet_speed;
        guard.setObservationValid(true);
        guard.observe(feedback, received);
    }

    bool apply(uint8_t events = Debug::NORMAL, TrackerState state = TrackerState::TRACKING,
               int elapsed_ms = 1, bool original = true) {
        cmd.fire_advice = original;
        guard.apply(cmd, state, events, image, pose, now,
                    received + std::chrono::milliseconds(elapsed_ms), 0.5, 0.2);
        return cmd.fire_advice;
    }
};

TEST_F(AdviceGuardTest, never_promotes_a_negative_advice_and_blocks_repeated_transition_ticks) {
    EXPECT_FALSE(apply(Debug::NORMAL, TrackerState::TRACKING, 1, false));
    EXPECT_TRUE(apply());
    for (auto flag : {Debug::ARMOR_SWITCH, Debug::MODEL_CHANGE, Debug::TARGET_CHANGE,
                      Debug::RESET, Debug::DISTANCE_RESET, Debug::TEMP_LOST, Debug::INVALID_STATE}) {
        EXPECT_FALSE(apply(flag));
        EXPECT_FALSE(apply(flag, TrackerState::TRACKING, 5));
    }
    for (auto state : {TrackerState::TEMP_LOST, TrackerState::DETECTING, TrackerState::LOST}) {
        EXPECT_FALSE(apply(Debug::NORMAL, state));
    }
}

TEST_F(AdviceGuardTest, rejects_missing_invalid_or_stale_feedback_and_nonfinite_commands) {
    guard = FireAdviceGuard{};
    guard.setObservationValid(true);
    EXPECT_FALSE(apply());
    guard.observe(feedback, received);
    EXPECT_FALSE(apply(Debug::NORMAL, TrackerState::TRACKING, 201));
    feedback.bullet_speed = 0;
    guard.observe(feedback, received);
    EXPECT_FALSE(apply());
    feedback.bullet_speed = 15;
    feedback.header.stamp.sec = 9;
    guard.observe(feedback, received);
    EXPECT_FALSE(apply());
    feedback.header.stamp = now;
    guard.observe(feedback, received);
    pose.sec = 9;
    EXPECT_FALSE(apply());
    pose.sec = 11;
    EXPECT_FALSE(apply());
    pose = now;
    image.sec = 9;
    EXPECT_FALSE(apply());
    image = now;
    cmd.yaw = std::numeric_limits<double>::quiet_NaN();
    EXPECT_FALSE(apply());
}

TEST_F(AdviceGuardTest, rejected_image_blocks_repeated_ticks_even_with_new_feedback) {
    ASSERT_TRUE(apply());
    guard.setObservationValid(false);
    EXPECT_FALSE(apply());
    guard.observe(feedback, received);
    EXPECT_FALSE(apply());
    guard.setObservationValid(true);
    EXPECT_TRUE(apply());
}

TEST_F(AdviceGuardTest, invalid_samples_cancel_previous_feedback_and_reject_bad_time) {
    feedback.roll = std::numeric_limits<double>::infinity();
    guard.observe(feedback, received);
    EXPECT_FALSE(apply());
    feedback.roll = 0.0;
    guard.observe(feedback, received);
    EXPECT_TRUE(apply());
    image = builtin_interfaces::msg::Time{};
    EXPECT_FALSE(apply());
    image = now;
    pose.nanosec = 1000000000u;
    EXPECT_FALSE(apply());
    pose = now;
    cmd.pitch_vel = std::numeric_limits<double>::infinity();
    EXPECT_FALSE(apply());
}

TEST(SolverSafety, stationary_target_keeps_level_zero_and_disabled_ballistics_veto_advice) {
    rclcpp::init(0, nullptr);
    FYT_REGISTER_LOGGER("armor_solver", "/tmp/qd_solver_safety_test", ERROR);
    rclcpp::NodeOptions options;
    options.append_parameter_override("solver.top0.max_out_error", 0.7);
    auto node = std::make_shared<rclcpp::Node>("solver_safety_test", options);
    node->declare_parameter("gimble_frame", "gimbal_link");
    Solver solver(node);
    EXPECT_EQ(solver.debugAimMode(), Debug::NO_SOLUTION);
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
        const double configured = i == 0 ? 0.11 : 0.05;
        node->set_parameter(rclcpp::Parameter("solver.predict2send_delay", configured));
        rm_interfaces::msg::SolverDebug debug;
        const auto cmd = solver.solve(target, node->now(), buffer, &debug);
        EXPECT_EQ(debug.image_stamp, target.header.stamp);
        EXPECT_EQ(debug.aim_mode, Debug::POINT_MODEL);
        EXPECT_EQ(debug.top_level, 0);
        EXPECT_DOUBLE_EQ(debug.shooting_range_width_mm, 135.0);
        EXPECT_DOUBLE_EQ(debug.shooting_range_height_mm, 135.0);
        EXPECT_DOUBLE_EQ(debug.max_out_error, 0.7);
        EXPECT_NEAR(debug.yaw_limit_mm, 47.25, 1e-6);
        EXPECT_NEAR(debug.pitch_limit_mm, 45.64, 1e-4);
        EXPECT_DOUBLE_EQ(debug.yaw_error_mm, 0.0);
        EXPECT_DOUBLE_EQ(debug.pitch_error_mm, 0.0);
        EXPECT_DOUBLE_EQ(debug.configured_predict2send_ms, configured * 1000.0);
        EXPECT_EQ(solver.get_top_level(), 0);
        EXPECT_EQ(solver.debugAimMode(), Debug::POINT_MODEL);
        EXPECT_EQ(solver.gimbalStamp(), pose.header.stamp);
        EXPECT_DOUBLE_EQ(cmd.bullet_speed, 23.0);
        EXPECT_DOUBLE_EQ(cmd.target_v_yaw, 0.0);
        EXPECT_FALSE(cmd.fire_advice);
    }
    rclcpp::shutdown();
}

TEST(SolverOffsets, degree_and_legacy_tables_produce_the_same_radian_commands) {
    rclcpp::init(0, nullptr);
    FYT_REGISTER_LOGGER("armor_solver", "/tmp/qd_solver_safety_test", ERROR);
    const auto solve = [](const std::vector<rclcpp::Parameter>& offsets) {
        rclcpp::NodeOptions options;
        options.parameter_overrides(offsets);
        options.append_parameter_override("solver.use_armor_top", true);
        options.append_parameter_override("solver.use_ballistic_compensation", false);
        auto node = std::make_shared<rclcpp::Node>("solver_offsets_test", options);
        node->declare_parameter("gimble_frame", "gimbal_link");
        Solver solver(node);
        auto buffer = std::make_shared<tf2_ros::Buffer>(node->get_clock());
        geometry_msgs::msg::TransformStamped pose;
        pose.header.frame_id = "odom";
        pose.header.stamp = node->now();
        pose.child_frame_id = "gimbal_link";
        pose.transform.rotation.w = 1.0;
        EXPECT_TRUE(buffer->setTransform(pose, "test", false));
        rm_interfaces::msg::Target target;
        target.header = pose.header;
        target.position_armor.x = 2.0;
        target.tracking = true;
        return solver.solve(target, node->now(), buffer);
    };

    const rclcpp::Parameter degrees("solver.angle_offset_deg",
                                    std::vector<std::string>{"0 6 -1 1 2.3 1.2"});
    const rclcpp::Parameter radians("solver.angle_offset", std::vector<std::string>{
        "0 6 -1 1 0.04014257279586958 0.020943951023931952"});
    const auto legacy = solve({radians});
    const auto current = solve({degrees});
    EXPECT_NEAR(current.pitch, -0.04014257279586958, 1e-12);
    EXPECT_NEAR(current.yaw, 0.020943951023931952, 1e-12);
    EXPECT_NEAR(current.pitch, legacy.pitch, 1e-12);
    EXPECT_NEAR(current.yaw, legacy.yaw, 1e-12);
    const rclcpp::Parameter other("solver.angle_offset", std::vector<std::string>{"0 6 -1 1 0 0"});
    const auto both = solve({other, degrees});
    EXPECT_DOUBLE_EQ(both.pitch, current.pitch);
    EXPECT_DOUBLE_EQ(both.yaw, current.yaw);
    rclcpp::shutdown();
}

TEST(SolverOffsets, converts_only_angles_and_rejects_invalid_entries) {
    using Unit = ManualCompensator::AngleUnit;
    ManualCompensator offsets;
    ASSERT_TRUE(offsets.updateMapFlow({"1 6 -1 1 -2.3 1.2  "}, Unit::DEGREES));
    const auto inside = offsets.angleHardCorrect(5.9, -0.9);
    EXPECT_NEAR(inside[0], -0.04014257279586958, 1e-12);
    EXPECT_NEAR(inside[1], 0.020943951023931952, 1e-12);
    const std::vector<double> zero{0.0, 0.0};
    EXPECT_EQ(offsets.angleHardCorrect(6.0, 0.0), zero);
    EXPECT_EQ(offsets.angleHardCorrect(2.0, 1.0), zero);
    EXPECT_FALSE(offsets.updateMapFlow({"6 8 -1 1 2.3° 1.2"}, Unit::DEGREES));
    EXPECT_FALSE(offsets.updateMapFlow({"6 8 -1 1 2.3"}, Unit::DEGREES));
    EXPECT_FALSE(offsets.updateMapFlow({"6 8 -1 1 2.3 1.2 0"}, Unit::DEGREES));
}

} // namespace
} // namespace qd::auto_aim

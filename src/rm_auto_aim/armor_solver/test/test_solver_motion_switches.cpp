#include <algorithm>
#include <cmath>
#include <memory>
#include <string>
#include <vector>

#include "armor_solver/armor_solver.hpp"
#include "gtest/gtest.h"

namespace qd::auto_aim {
class SolverMotionSwitches : public ::testing::Test {
protected:
    static void SetUpTestSuite() {
        if (!rclcpp::ok()) {
            int argc = 0;
            rclcpp::init(argc, nullptr);
        }
        FYT_REGISTER_LOGGER("armor_solver", "/tmp/qyg-mpc-test-log", INFO);
    }
    void SetUp() override {
        rclcpp::NodeOptions options;
        options.parameter_overrides({
            rclcpp::Parameter("solver.use_ballistic_compensation", false),
            rclcpp::Parameter("solver.compensator_type", "ideal"),
            rclcpp::Parameter("solver.mpc.fire_thresh", 100.0)});
        node_ = std::make_shared<rclcpp::Node>("solver_mpc_test", options);
        node_->declare_parameter("gimble_frame", "gimbal_link");
        solver_ = std::make_unique<Solver>(node_);
        buffer_ = std::make_shared<tf2_ros::Buffer>(node_->get_clock());
        geometry_msgs::msg::TransformStamped transform;
        transform.header.stamp = now_;
        transform.header.frame_id = "odom";
        transform.child_frame_id = "gimbal_link";
        transform.transform.rotation.w = 1;
        ASSERT_TRUE(buffer_->setTransform(transform, "test", true));
        target_.header = transform.header;
        target_.tracking = true;
        target_.id = "3";
        target_.armors_num = 4;
        target_.position.x = 5.2;
        target_.radius_list = {0.2, 0.2, 0.2, 0.2};
        target_.dz_list = {0, 0, 0, 0};
        feedback_.header = target_.header;
        feedback_.mode = 0;
        feedback_.bullet_speed = 16;
    }
    rm_interfaces::msg::GimbalCmd solve() {
        return solver_->solve(target_, now_, buffer_);
    }
    rclcpp::Time now_{100, 0, RCL_ROS_TIME};
    std::shared_ptr<rclcpp::Node> node_;
    std::unique_ptr<Solver> solver_;
    std::shared_ptr<tf2_ros::Buffer> buffer_;
    rm_interfaces::msg::Target target_;
    rm_interfaces::msg::SerialReceiveData feedback_;
};

TEST_F(SolverMotionSwitches, exposesOnlySupportedPlannerParameters) {
    EXPECT_TRUE(node_->has_parameter("solver.mpc.position_weight"));
    EXPECT_TRUE(node_->has_parameter("solver.mpc.max_iterations"));
    EXPECT_TRUE(node_->has_parameter("solver.predict2send_delay"));
    for (const auto* name: {
             "solver.shooting_range_width", "solver.shooting_range_height",
             "solver.controller_delay", "solver.use_armor_top", "solver.mpc.enabled",
             "solver.mpc.feedback_timeout", "solver.mpc.target_timeout", "solver.mpc.dt",
             "solver.mpc.horizon", "solver.mpc.yaw.acceleration_tolerance",
             "solver.mpc.pitch.acceleration_tolerance", "solver.gravity", "solver.iteration_times",
             "solver.rk4.time_step", "solver.rk4.max_steps", "solver.rk4.hit_distance_threshold"}) {
        EXPECT_FALSE(node_->has_parameter(name)) << name;
    }
}

TEST_F(SolverMotionSwitches, plansWithoutFeedback) {
    const auto command = solve();
    ASSERT_TRUE(command.reference_valid) << command.reference_status;
    EXPECT_NEAR(command.yaw, 0, 1e-8);
    EXPECT_NEAR(command.pitch, 0, 1e-8);
    EXPECT_TRUE(command.fire_advice);
    const auto& debug = solver_->get_mpc_debug();
    EXPECT_TRUE(debug.valid);
    EXPECT_EQ(debug.id, target_.id);
    EXPECT_EQ(debug.plate, 0);
    EXPECT_EQ(debug.plates.size(), 100U);
    ASSERT_EQ(debug.mid, 50);
    ASSERT_EQ(debug.offsets.size(), 100U);
    EXPECT_DOUBLE_EQ(debug.offsets[debug.mid], 0.0);
    ASSERT_EQ(debug.yaw_refs.size(), debug.offsets.size());
    ASSERT_EQ(debug.pitch_refs.size(), debug.offsets.size());
    EXPECT_DOUBLE_EQ(debug.yaw_refs[debug.mid], debug.ref_yaw);
    EXPECT_DOUBLE_EQ(debug.pitch_refs[debug.mid], debug.ref_pitch);
    EXPECT_EQ(debug.yaw.positions.size(), debug.offsets.size());
    EXPECT_EQ(debug.yaw.velocities.size(), debug.offsets.size());
    EXPECT_EQ(debug.yaw.accelerations.size() + 1, debug.offsets.size());
    EXPECT_DOUBLE_EQ(command.mpc_ms, debug.yaw.solve_time_ms + debug.pitch.solve_time_ms);
}

TEST_F(SolverMotionSwitches, separates_manual_prediction_from_reference_time) {
    target_.velocity.y = 0.8;
    target_.velocity.z = 0.15;
    solver_->update_bullet_speed(16.0);
    const auto before = solve();
    ASSERT_TRUE(before.reference_valid);
    const auto first_plate = solver_->get_mpc_debug().eval_plate;
    EXPECT_GT(before.exp_yaw, 0.0);
    EXPECT_NEAR(solver_->get_mpc_debug().ref_yaw, before.exp_yaw, 1e-10);
    ASSERT_TRUE(node_->set_parameter(
        rclcpp::Parameter("solver.additional_prediction_time", 0.012)
    ).successful);
    const auto after = solve();
    ASSERT_TRUE(after.reference_valid);
    EXPECT_DOUBLE_EQ(before.extra_ms, 0.0);
    EXPECT_DOUBLE_EQ(after.extra_ms, 12.0);
    EXPECT_EQ(before.header.stamp, after.header.stamp);
    EXPECT_NEAR(after.exp_yaw, before.exp_yaw, 1e-10);
    EXPECT_NEAR(after.exp_pitch, before.exp_pitch, 1e-10);
    const auto& debug = solver_->get_mpc_debug();
    EXPECT_EQ(debug.eval_plate, first_plate);
    EXPECT_GT(debug.ref_yaw, after.exp_yaw);
    EXPECT_LT(debug.ref_pitch, after.exp_pitch);
    EXPECT_GT(after.yaw, before.yaw);
}

TEST_F(SolverMotionSwitches, separates_manual_pitch_from_ballistic_and_command_sign) {
    rclcpp::NodeOptions options;
    options.parameter_overrides({
        rclcpp::Parameter("solver.use_ballistic_compensation", false),
        rclcpp::Parameter("solver.angle_offset", std::vector<std::string> { "0 10 -2 2 1.25 0" })
    });
    auto node = std::make_shared<rclcpp::Node>("solver_offset_test", options);
    node->declare_parameter("gimble_frame", "gimbal_link");
    Solver solver(node);
    const auto cmd = solver.solve(target_, now_, buffer_);
    ASSERT_TRUE(cmd.reference_valid);
    const auto data = solver.get_ballistic_debug();
    ASSERT_TRUE(data);
    EXPECT_DOUBLE_EQ(data->compensated_pitch_rad, data->geometric_pitch_rad);
    EXPECT_NEAR(data->pitch_offset_rad, 1.25 * M_PI / 180.0, 1e-12);
    EXPECT_NEAR(cmd.exp_pitch, -data->pitch_offset_rad, 1e-12);
}

TEST_F(SolverMotionSwitches, appliesConfiguredYawOffsetsToMpcCommand) {
    rclcpp::NodeOptions options;
    options.parameter_overrides({
        rclcpp::Parameter("solver.use_ballistic_compensation", false),
        rclcpp::Parameter("solver.compensator_type", "ideal"),
        rclcpp::Parameter("solver.angle_offset", std::vector<std::string> {
            "0.01 0.8 -3.0 3.0 0.0 0.0",
            "0.8 2.4 -3.0 3.0 1.5 -36.0",
            "2.4 3.2 -3.0 3.0 1.7 46.3",
            "3.2 4.0 -3.0 3.0 1.9 0.0",
            "4.0 5.2 -3.0 3.0 2.1 0.0"})});
    auto offset_node = std::make_shared<rclcpp::Node>("solver_offset_test", options);
    offset_node->declare_parameter("gimble_frame", "gimbal_link");
    Solver offset_solver(offset_node);
    // 最近装甲板比车体中心近 0.2 m，覆盖两段非零补偿及一段零补偿。
    for (const auto& sample: std::vector<std::pair<double, double>> {
             {2.0, -36.0}, {2.8, 46.3}, {3.6, 0.0}}) {
        SCOPED_TRACE(sample.first);
        target_.position.x = sample.first + 0.2;
        const auto command = offset_solver.solve(target_, now_, buffer_);
        ASSERT_TRUE(command.reference_valid) << command.reference_status;
        const double expected_yaw = sample.second * M_PI / 180.0;
        EXPECT_NEAR(command.exp_yaw, expected_yaw, 1e-8);
        EXPECT_NEAR(command.yaw, expected_yaw, 1e-6);
        EXPECT_NEAR(offset_solver.get_mpc_debug().ref_yaw, expected_yaw, 1e-8);
    }
}

TEST_F(SolverMotionSwitches, keepsSelectionAndTrajectoryWhenMpcOutputIsRejected) {
    rclcpp::NodeOptions options;
    options.parameter_overrides({
        rclcpp::Parameter("solver.use_ballistic_compensation", false),
        rclcpp::Parameter("solver.compensator_type", "ideal"),
        rclcpp::Parameter("solver.mpc.yaw.max_acceleration", 0.001)});
    auto diagnostic_node = std::make_shared<rclcpp::Node>("solver_debug_test", options);
    diagnostic_node->declare_parameter("gimble_frame", "gimbal_link");
    Solver diagnostic_solver(diagnostic_node);
    target_.yaw = 0.5;
    target_.v_yaw = 3.0;
    const auto command = diagnostic_solver.solve(target_, now_, buffer_);
    ASSERT_FALSE(command.reference_valid);
    EXPECT_EQ(command.reference_status, "invalid_mpc_output");
    const auto& debug = diagnostic_solver.get_mpc_debug();
    EXPECT_EQ(debug.status, command.reference_status);
    EXPECT_FALSE(debug.valid);
    EXPECT_DOUBLE_EQ(debug.target_wz, target_.v_yaw);
    ASSERT_EQ(debug.plates.size(), 100U);
    EXPECT_EQ(debug.plate, debug.plates[50]);
    EXPECT_DOUBLE_EQ(debug.ref_yaw, command.exp_yaw);
    EXPECT_TRUE(debug.yaw.attempted);
    EXPECT_EQ(debug.yaw.status, "acceleration_limit");
    EXPECT_GT(debug.yaw.acceleration_excess(), debug.yaw.acceleration_tolerance);
    ASSERT_EQ(debug.yaw.positions.size(), 100U);
    EXPECT_NEAR(debug.yaw.positions[50], debug.yaw.output.position, 1e-12);
    target_.tracking = false;
    diagnostic_solver.solve(target_, now_, buffer_);
    EXPECT_EQ(diagnostic_solver.get_mpc_debug().plate, -1);
    EXPECT_TRUE(diagnostic_solver.get_mpc_debug().plates.empty());
    EXPECT_FALSE(diagnostic_solver.get_mpc_debug().yaw.attempted);
}

TEST_F(SolverMotionSwitches, usesWholeTargetForYaw) {
    const auto command = solve();
    ASSERT_TRUE(command.reference_valid) << command.reference_status;
    EXPECT_NEAR(command.yaw, 0, 1e-8);
}

TEST_F(SolverMotionSwitches, PreservesGoodFeedbackOnlyForDuplicateAndOutOfOrder) {
    using Feedback = rm_interfaces::msg::SerialReceiveData;
    feedback_.yaw = 0.25;
    solver_->update_feedback(feedback_);
    feedback_.yaw = 0.50;
    feedback_.pose_valid = false;
    for (auto status: { Feedback::POSE_DUPLICATE, Feedback::POSE_OUT_OF_ORDER }) {
        feedback_.pose_sync_status = status;
        solver_->update_feedback(feedback_);
        const auto command = solve();
        ASSERT_TRUE(command.reference_valid);
        EXPECT_NEAR(command.yaw_diff, command.yaw - 0.25, 1e-6);
    }
    feedback_.pose_sync_status = Feedback::POSE_INVALID;
    solver_->update_feedback(feedback_);
    EXPECT_DOUBLE_EQ(solve().yaw_diff, 0.0);
    feedback_.header.stamp.sec -= 1;
    feedback_.pose_valid = true;
    feedback_.pose_sync_status = Feedback::POSE_RESET;
    solver_->update_feedback(feedback_);
    const auto restored = solve();
    EXPECT_NEAR(restored.yaw_diff, restored.yaw - 0.5, 1e-6);
    feedback_.pose_sync_status = Feedback::POSE_NORMAL;
    feedback_.pose_stamp_fallback = true;
    solver_->update_feedback(feedback_);
    EXPECT_DOUBLE_EQ(solve().yaw_diff, 0.0);
}

TEST_F(SolverMotionSwitches, feedbackAgeModeAndFrameDoNotGatePlanner) {
    feedback_.mode = 2;
    feedback_.header.frame_id = "other_frame";
    solver_->update_feedback(feedback_);
    now_ += rclcpp::Duration::from_seconds(0.4);
    const auto command = solve();
    EXPECT_TRUE(command.reference_valid) << command.reference_status;
    EXPECT_TRUE(command.fire_advice);
}

TEST_F(SolverMotionSwitches, missingGimbalTransformDoesNotGatePlanner) {
    buffer_ = std::make_shared<tf2_ros::Buffer>(node_->get_clock());
    const auto command = solve();
    EXPECT_TRUE(command.reference_valid) << command.reference_status;
}

TEST_F(SolverMotionSwitches, preservesBallisticCompensation) {
    node_->set_parameter(rclcpp::Parameter("solver.use_ballistic_compensation", true));
    solver_->update_bullet_speed(16);
    const auto command = solve();
    ASSERT_TRUE(command.reference_valid) << command.reference_status;
    EXPECT_LT(command.exp_pitch, 0);
    EXPECT_LT(command.pitch, 0);
}

TEST_F(SolverMotionSwitches, windowUsesNearestPlateAtEachSample) {
    target_.yaw = 0.5;
    target_.v_yaw = 3.0;
    const auto command = solve();
    ASSERT_TRUE(command.reference_valid) << command.reference_status;
    // 无弹速样本时飞行时间为0，独立计算四板最近板参考（含额外前后端点）。
    const auto angle = [&](int k) {
        double nearest = 1e10;
        double yaw = 0;
        for (int i = 0; i < 4; ++i) {
            const double phase = 0.5 + 3.0 * (k - 50) * 0.01 + i * M_PI / 2;
            const double x = 5.2 - 0.2 * std::cos(phase);
            const double y = -0.2 * std::sin(phase);
            if (std::hypot(x, y) < nearest) {
                nearest = std::hypot(x, y);
                yaw = std::atan2(y, x);
            }
        }
        return yaw;
    };
    std::vector<double> reference, velocity;
    const double anchor = angle(50);
    for (int k = 0; k < 100; ++k) {
        reference.push_back(std::remainder(angle(k) - anchor, 2.0 * M_PI));
        velocity.push_back(std::remainder(angle(k + 1) - angle(k - 1), 2.0 * M_PI) / 0.02);
    }
    AxisMpc expected(AxisMpc::Config{});
    const auto plan = expected.plan(reference, &velocity);
    ASSERT_TRUE(plan);
    EXPECT_NEAR(command.yaw, plan->position + anchor, 1e-5);
    EXPECT_NEAR(command.yaw_vel_rad_s, plan->velocity, 1e-4);
    EXPECT_NEAR(command.yaw_acc_rad_s2, plan->acceleration, 1e-3);
    const auto& indices = solver_->get_mpc_debug().plates;
    const bool has_switch = std::adjacent_find(
        indices.begin(), indices.end(), [](int lhs, int rhs) { return lhs != rhs; }
    ) != indices.end();
    EXPECT_TRUE(has_switch);
    EXPECT_TRUE(command.fire_advice);
}

TEST_F(SolverMotionSwitches, inhibitsFireWhenSelectionChangesNearFireSample) {
    constexpr int fire_index = 52;
    constexpr int guard_samples = 5;
    target_.yaw = M_PI / 4.0 - 0.045;
    target_.v_yaw = 3.0;

    const auto command = solve();

    ASSERT_TRUE(command.reference_valid) << command.reference_status;
    const auto& indices = solver_->get_mpc_debug().plates;
    ASSERT_EQ(indices.size(), 100U);
    const auto switch_begin = indices.begin() + fire_index - guard_samples;
    const auto switch_end = indices.begin() + fire_index + guard_samples + 1;
    const bool switches_near_fire = std::adjacent_find(
        switch_begin, switch_end, [](int lhs, int rhs) { return lhs != rhs; }
    ) != switch_end;
    EXPECT_TRUE(switches_near_fire);
    EXPECT_FALSE(command.fire_advice);
}

TEST_F(SolverMotionSwitches, allowsFireWhenSelectionChangesBetweenPlans) {
    ASSERT_TRUE(solve().reference_valid);
    target_.yaw = M_PI / 2.0;

    const auto command = solve();

    ASSERT_TRUE(command.reference_valid) << command.reference_status;
    EXPECT_EQ(solver_->get_mpc_debug().plate, 3);
    EXPECT_TRUE(command.fire_advice);
}

TEST_F(SolverMotionSwitches, allowsFireWhenTargetIdentityChanges) {
    ASSERT_TRUE(solve().reference_valid);
    target_.id = "4";

    const auto command = solve();

    ASSERT_TRUE(command.reference_valid) << command.reference_status;
    EXPECT_TRUE(command.fire_advice);
}

TEST_F(SolverMotionSwitches, acceptsSmallTwoAxisPlanningError) {
    rclcpp::NodeOptions options;
    options.parameter_overrides({
        rclcpp::Parameter("solver.use_ballistic_compensation", false),
        rclcpp::Parameter("solver.mpc.fire_thresh", 0.003)});
    auto node = std::make_shared<rclcpp::Node>("solver_fire_advice_test", options);
    node->declare_parameter("gimble_frame", "gimbal_link");
    Solver solver(node);

    const auto command = solver.solve(target_, now_, buffer_);

    ASSERT_TRUE(command.reference_valid) << command.reference_status;
    EXPECT_TRUE(command.fire_advice);
}

} // namespace qd::auto_aim

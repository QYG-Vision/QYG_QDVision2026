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
            rclcpp::Parameter("solver.compensator_type", "ideal")});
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
    EXPECT_TRUE(node_->has_parameter("fire_ctrl_conf.norm_dispersion_yaw_degree"));
    EXPECT_TRUE(node_->has_parameter("fire_ctrl_conf.norm_dispersion_pitch_degree"));
    EXPECT_FALSE(node_->has_parameter("fire_ctrl_conf.min_fire_thres_yaw_degree"));
    EXPECT_FALSE(node_->has_parameter("fire_ctrl_conf.min_fire_thres_pitch_degree"));
    for (const auto* name: {
             "solver.mpc.fire_thresh", "solver.mpc.armor_switch_guard_time",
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
    EXPECT_FALSE(command.fire_advice);
    const auto& debug = solver_->get_mpc_debug();
    EXPECT_TRUE(debug.valid);
    EXPECT_FALSE(debug.tolerance.valid()); // 没有有效弹速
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
    const auto initial_tolerance = solver_->get_mpc_debug().tolerance;
    ASSERT_TRUE(initial_tolerance.valid());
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
    EXPECT_DOUBLE_EQ(debug.tolerance.yaw, initial_tolerance.yaw);
    EXPECT_DOUBLE_EQ(debug.tolerance.pitch, initial_tolerance.pitch);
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
    EXPECT_FALSE(command.fire_advice);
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
    EXPECT_TRUE(solver_->get_mpc_debug().tolerance.valid());
    EXPECT_LT(command.exp_pitch, 0);
    EXPECT_LT(command.pitch, 0);
}

TEST_F(SolverMotionSwitches, sentry_ceres_configuration_computes_both_edges) {
    rclcpp::NodeOptions options;
    options.parameter_overrides({
        rclcpp::Parameter("solver.compensator_type", "ceres"),
        rclcpp::Parameter("solver.resistance", 0.022928514188),
        rclcpp::Parameter("solver.predict2send_delay", 0.004)
    });
    auto node = std::make_shared<rclcpp::Node>("solver_ceres_test", options);
    node->declare_parameter("gimble_frame", "gimbal_link");
    Solver other(node);
    target_.position.x = 4.2;
    other.update_bullet_speed(22.0);
    const auto command = other.solve(target_, now_, buffer_);
    ASSERT_TRUE(command.reference_valid) << command.reference_status;
    const auto& debug = other.get_mpc_debug();
    ASSERT_TRUE(debug.tolerance.valid());
    EXPECT_NEAR(debug.tolerance.yaw * 180.0 / M_PI, 0.466856, 1e-6);
    EXPECT_GT(debug.tolerance.pitch * 180.0 / M_PI, 0.35);
    EXPECT_LT(debug.tolerance.pitch * 180.0 / M_PI, 0.45);
    EXPECT_EQ(rclcpp::Time(command.header.stamp).nanoseconds(), now_.nanoseconds() + 4000000);
    EXPECT_FALSE(command.fire_advice);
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
    EXPECT_FALSE(command.fire_advice);
}

TEST_F(SolverMotionSwitches, nearby_switch_does_not_invalidate_current_tolerance) {
    solver_->update_bullet_speed(16.0);
    target_.position.x = 2.2;
    target_.yaw = M_PI / 4.0 - 0.44;
    target_.v_yaw = 3.0;
    const auto command = solve();
    ASSERT_TRUE(command.reference_valid) << command.reference_status;
    const auto& debug = solver_->get_mpc_debug();
    ASSERT_EQ(debug.plates.size(), 100U);
    EXPECT_NE(debug.plates[47], debug.plates[57]);
    EXPECT_TRUE(debug.tolerance.valid());
    EXPECT_FALSE(command.fire_advice); // 单独的规划器没有实测许可权
}

TEST_F(SolverMotionSwitches, keepsReferenceWhenSelectionChangesBetweenPlans) {
    ASSERT_TRUE(solve().reference_valid);
    target_.yaw = M_PI / 2.0;

    const auto command = solve();

    ASSERT_TRUE(command.reference_valid) << command.reference_status;
    EXPECT_EQ(solver_->get_mpc_debug().plate, 3);
    EXPECT_FALSE(command.fire_advice);
}

TEST_F(SolverMotionSwitches, keepsReferenceWhenTargetIdentityChanges) {
    ASSERT_TRUE(solve().reference_valid);
    target_.id = "4";

    const auto command = solve();

    ASSERT_TRUE(command.reference_valid) << command.reference_status;
    EXPECT_FALSE(command.fire_advice);
}

TEST_F(SolverMotionSwitches, execution_delays_shift_only_the_future_facing_angle) {
    target_.position.x = 3.2;
    target_.v_yaw = 1.5;
    solver_->update_bullet_speed(16.0);
    const auto baseline = solve();
    ASSERT_TRUE(baseline.reference_valid);
    const auto& original = solver_->get_mpc_debug();
    ASSERT_TRUE(original.tolerance.valid());

    const auto run_with_delays = [&](double pc, double motor, double exit) {
        rclcpp::NodeOptions options;
        options.parameter_overrides({
            rclcpp::Parameter("solver.use_ballistic_compensation", false),
            rclcpp::Parameter("solver.pc_to_mcu_ms", pc),
            rclcpp::Parameter("solver.mcu_to_motor_ms", motor),
            rclcpp::Parameter("solver.motor_to_exit_ms", exit)
        });
        auto node = std::make_shared<rclcpp::Node>("solver_delay_test", options);
        node->declare_parameter("gimble_frame", "gimbal_link");
        Solver other(node);
        other.update_bullet_speed(16.0);
        const auto cmd = other.solve(target_, now_, buffer_);
        const auto& debug = other.get_mpc_debug();
        EXPECT_TRUE(cmd.reference_valid);
        EXPECT_EQ(cmd.header.stamp, baseline.header.stamp);
        EXPECT_DOUBLE_EQ(cmd.exp_yaw, baseline.exp_yaw);
        EXPECT_DOUBLE_EQ(cmd.exp_pitch, baseline.exp_pitch);
        EXPECT_DOUBLE_EQ(debug.tolerance.yaw, original.tolerance.yaw);
        EXPECT_DOUBLE_EQ(debug.tolerance.pitch, original.tolerance.pitch);
        return debug.future_facing_rad;
    };
    const auto combined = run_with_delays(2.0, 4.0, 6.0);
    EXPECT_GT(combined, original.future_facing_rad);
    // 延迟只移动未来姿态，在调速区间内应随面对角增大而降速。
    const FeedRateConfig profile { 10.0, 25.0, 0, 20 };
    const auto before = profile.request_hz(original.future_facing_rad);
    const auto after = profile.request_hz(combined);
    ASSERT_TRUE(before && after);
    EXPECT_LT(*after, *before);
    EXPECT_NEAR(combined, run_with_delays(12.0, 0.0, 0.0), 1e-10);
}

TEST_F(SolverMotionSwitches, manual_corrections_do_not_change_tolerance) {
    rclcpp::NodeOptions options;
    options.parameter_overrides({
        rclcpp::Parameter("solver.use_ballistic_compensation", false),
        rclcpp::Parameter("solver.angle_offset", std::vector<std::string> { "0 10 -2 2 1.25 2" })
    });
    auto node = std::make_shared<rclcpp::Node>("solver_tolerance_offset_test", options);
    node->declare_parameter("gimble_frame", "gimbal_link");
    Solver other(node);
    solver_->update_bullet_speed(16.0);
    other.update_bullet_speed(16.0);
    const auto baseline = solve();
    const auto changed = other.solve(target_, now_, buffer_);
    EXPECT_NE(changed.exp_yaw, baseline.exp_yaw);
    EXPECT_NE(changed.exp_pitch, baseline.exp_pitch);
    const auto& a = solver_->get_mpc_debug().tolerance;
    const auto& b = other.get_mpc_debug().tolerance;
    ASSERT_TRUE(a.valid());
    EXPECT_DOUBLE_EQ(a.yaw, b.yaw);
    EXPECT_DOUBLE_EQ(a.pitch, b.pitch);
}

} // namespace qd::auto_aim

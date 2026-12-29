#include "armor_solver/tracking_monitor.hpp"

#include "armor_solver/debug_curves.hpp"

#include <cmath>
#include <limits>

#include <gtest/gtest.h>
#include <rclcpp/time.hpp>

namespace qd::auto_aim {
namespace {
    struct MonitorTest : ::testing::Test {
        TrackingMonitor monitor;
        rm_interfaces::msg::GimbalCmd cmd;
        rm_interfaces::msg::SerialReceiveData feedback;

        void SetUp() override {
            cmd.id = "3";
            cmd.reference_valid = true;
            cmd.header.frame_id = "odom";
            feedback.header.frame_id = "odom";
            feedback.pose_valid = true;
        }

        void record(int64_t ms) {
            cmd.header.stamp = rclcpp::Time(ms * 1000000);
            monitor.record(cmd, { cmd.exp_yaw, cmd.exp_pitch, 0, 0 });
        }

        auto observe(int64_t ms) {
            feedback.header.stamp = rclcpp::Time(ms * 1000000);
            return monitor.observe(feedback);
        }
    };

    TEST_F(MonitorTest, interpolatesAtFeedbackTimeAcrossYawWrap) {
        cmd.yaw = M_PI - 0.1;
        cmd.exp_yaw = M_PI - 0.05;
        cmd.pitch = 0.1;
        cmd.exp_pitch = 0.2;
        record(100);
        cmd.yaw = -M_PI + 0.1;
        cmd.exp_yaw = -M_PI + 0.15;
        cmd.pitch = 0.3;
        cmd.exp_pitch = 0.4;
        record(104);
        feedback.yaw = -M_PI + 0.01;
        feedback.pitch = 0.25;
        const auto result = observe(102);
        ASSERT_TRUE(result);
        const auto& s = *result;
        EXPECT_EQ(s.header.stamp, feedback.header.stamp);
        EXPECT_DOUBLE_EQ(s.gap_ms, 4);
        EXPECT_NEAR(s.yaw.plan_err, 0.05, 1e-6);
        EXPECT_NEAR(s.yaw.track_err, -0.01, 1e-6);
        EXPECT_NEAR(s.yaw.err, 0.04, 1e-6);
        EXPECT_NEAR(s.pitch.track_err, -0.05, 1e-6);
        EXPECT_NEAR(s.pitch.plan_err, 0.1, 1e-6);
        EXPECT_NEAR(s.pitch.err, 0.05, 1e-6);
        const auto msg = make_tracking_debug(s);
        EXPECT_EQ(msg.header.stamp, feedback.header.stamp);
        EXPECT_NEAR(msg.yaw.err, 0.04 * 180.0 / M_PI, 1e-4);
        EXPECT_NEAR(msg.pitch.track_err, -0.05 * 180.0 / M_PI, 1e-4);
        EXPECT_NEAR(msg.pitch.rmse, 0.05 * 180.0 / M_PI, 1e-4);
        EXPECT_NEAR(result->pitch.rmse, 0.05, 1e-6);
    }

    TEST_F(MonitorTest, separates_the_evaluation_angle_from_the_advanced_mpc_reference) {
        cmd.exp_yaw = 0.1;
        cmd.exp_pitch = -0.2;
        cmd.yaw = 0.15;
        cmd.pitch = -0.18;
        cmd.header.stamp = rclcpp::Time(100'000'000);
        EXPECT_FALSE(monitor.record(cmd, { 0.16, -0.17, 0, 0 }));
        cmd.header.stamp = rclcpp::Time(104'000'000);
        EXPECT_TRUE(monitor.record(cmd, { 0.18, -0.15, 0, 0 }));
        feedback.yaw = 0.1;
        feedback.pitch = -0.2;
        const auto aligned = observe(102);
        ASSERT_TRUE(aligned);
        EXPECT_NEAR(aligned->yaw.err, 0.0, 1e-6);
        EXPECT_NEAR(aligned->pitch.err, 0.0, 1e-6);
        EXPECT_NEAR(aligned->yaw.mpc_ref, 0.17, 1e-12);
        EXPECT_NEAR(aligned->yaw.plan_err, 0.02, 1e-12);
        EXPECT_NEAR(aligned->pitch.plan_err, 0.02, 1e-12);
        EXPECT_NEAR(aligned->yaw.track_err, 0.05, 1e-6);
    }

    TEST_F(MonitorTest, requires_fresh_same_plate_feedback_after_either_reference_switches) {
        AccuracyManager manager;
        cmd.distance = 4.0;
        cmd.header.stamp = rclcpp::Time(100'000'000);
        EXPECT_FALSE(monitor.record(cmd, { 0.0, 0.0, 0, 0 }));
        const auto initial = observe(100);
        ASSERT_TRUE(initial && manager.observe(*initial));
        ASSERT_NE(manager.current(monitor.armor_start_ns()), nullptr);
        cmd.header.stamp = rclcpp::Time(104'000'000);
        EXPECT_TRUE(monitor.record(cmd, { 0.0, 0.0, 1, 0 }));
        // MPC 先切板，两条参考暂时异板，只允许发布跟踪曲线。
        EXPECT_EQ(monitor.armor_start_ns(), 104'000'000);
        EXPECT_FALSE(manager.current(monitor.armor_start_ns()));
        EXPECT_FALSE(observe(102));
        const auto mismatch = observe(104);
        ASSERT_TRUE(mismatch);
        EXPECT_EQ(mismatch->plate, -1);
        EXPECT_FALSE(manager.observe(*mismatch));
        EXPECT_TRUE(std::isnan(mismatch->yaw.rmse));
        EXPECT_EQ(manager.current(monitor.armor_start_ns()), nullptr);

        cmd.header.stamp = rclcpp::Time(108'000'000);
        EXPECT_TRUE(monitor.record(cmd, { 0.04, 0.0, 1, 1 }));
        // 独立期望切板同样禁止跨板插值，必须等到同板的新反馈。
        EXPECT_EQ(monitor.armor_start_ns(), 108'000'000);
        EXPECT_FALSE(observe(106));
        EXPECT_EQ(manager.current(monitor.armor_start_ns()), nullptr);
        const auto aligned = observe(108);
        ASSERT_TRUE(aligned && manager.observe(*aligned));
        EXPECT_TRUE(aligned->new_segment);
        EXPECT_EQ(aligned->plate, 1);
        EXPECT_EQ(aligned->rmse_count, 1U);
        const auto* current = manager.current(monitor.armor_start_ns());
        ASSERT_TRUE(current);
        EXPECT_DOUBLE_EQ(current->span_ms, 0.0);
        EXPECT_DOUBLE_EQ(current->rms, 0.0);
        EXPECT_DOUBLE_EQ(current->yaw_err, 0.0);
        EXPECT_EQ(fire_block_reason(true, true, true, current, 0.2, "waiting"), nullptr);

        // 仅独立期望切走又切回，中途没有反馈，也不能沿用先前的合格样本。
        cmd.header.stamp = rclcpp::Time(112'000'000);
        EXPECT_TRUE(monitor.record(cmd, { 0.04, 0.0, 1, 2 }));
        EXPECT_EQ(manager.current(monitor.armor_start_ns()), nullptr);
        cmd.header.stamp = rclcpp::Time(116'000'000);
        EXPECT_TRUE(monitor.record(cmd, { 0.04, 0.0, 1, 1 }));
        EXPECT_EQ(monitor.armor_start_ns(), 116'000'000);
        EXPECT_EQ(manager.current(monitor.armor_start_ns()), nullptr);
        const auto returned = observe(116);
        ASSERT_TRUE(returned && manager.observe(*returned));
        EXPECT_TRUE(returned->new_segment);
        current = manager.current(monitor.armor_start_ns());
        ASSERT_TRUE(current);
        EXPECT_DOUBLE_EQ(current->span_ms, 0.0);
    }

    TEST_F(MonitorTest, rejectsInvalidRepeatedAndUnbracketedSamples) {
        record(100);
        record(104);
        EXPECT_FALSE(observe(99));
        EXPECT_FALSE(observe(105));
        feedback.pose_valid = false;
        EXPECT_FALSE(observe(100));
        feedback.pose_valid = true;
        feedback.pose_stamp_fallback = true;
        EXPECT_FALSE(observe(100));
        feedback.pose_stamp_fallback = false;
        feedback.header.frame_id = "other";
        EXPECT_FALSE(observe(100));
        feedback.header.frame_id = "odom";
        feedback.pitch = std::numeric_limits<float>::quiet_NaN();
        EXPECT_FALSE(observe(100));
        feedback.pitch = 0;
        feedback.mcu_stamp_valid = true;
        feedback.mcu_timestamp = 7;
        ASSERT_TRUE(observe(101));
        EXPECT_FALSE(observe(102));
        feedback.mcu_timestamp = 8;
        EXPECT_FALSE(observe(100));
        EXPECT_FALSE(observe(101));
        const auto result = observe(104);
        ASSERT_TRUE(result);
        EXPECT_EQ(result->rmse_count, 2U);
    }

    TEST_F(MonitorTest, expiresOldSamplesAtOneSecond) {
        record(100);
        feedback.pitch = 1;
        ASSERT_TRUE(observe(100));
        feedback.pitch = -2;
        for (int i = 104; i <= 1100; i += 4) {
            record(i);
            const auto r = observe(i);
            ASSERT_TRUE(r);
            if (i == 104) {
                EXPECT_DOUBLE_EQ(r->pitch.rmse, std::sqrt(2.5));
            }
            if (i == 1100) {
                EXPECT_EQ(r->rmse_count, 250U);
                EXPECT_DOUBLE_EQ(r->pitch.rmse, 2.0);
                EXPECT_NEAR(r->rmse_span_ms, 996.0, 1e-8);
            }
        }
    }

    TEST_F(MonitorTest, separatesTargetsInvalidPlansAndDiscontinuities) {
        record(100);
        ASSERT_TRUE(observe(100));
        cmd.id = "4";
        record(104);
        EXPECT_FALSE(observe(102));
        auto r = observe(104);
        ASSERT_TRUE(r);
        EXPECT_EQ(r->rmse_count, 1U);
        cmd.reference_valid = false;
        record(108);
        cmd.reference_valid = true;
        record(112);
        EXPECT_FALSE(observe(108));
        record(200);
        EXPECT_FALSE(observe(150));
        record(50);
        ASSERT_TRUE(observe(50));
        monitor.reset();
        EXPECT_FALSE(observe(50));
    }

    TEST_F(MonitorTest, aligns_distance_without_requiring_velocity_or_tracking_subscribers) {
        cmd.distance = 4.0;
        cmd.exp_yaw = M_PI - 0.01;
        record(100);
        cmd.distance = 6.0;
        cmd.exp_yaw = -M_PI + 0.01;
        record(104);
        feedback.yaw = -M_PI;
        feedback.yaw_actual_vel_rad_s = std::numeric_limits<float>::quiet_NaN();
        feedback.header.stamp = rclcpp::Time(102'000'000);
        monitor.enqueue(feedback, {});
        const auto result = monitor.next(false);
        ASSERT_TRUE(result);
        EXPECT_DOUBLE_EQ(result->distance_m, 5.0);
        EXPECT_NEAR(result->yaw.err, 0.0, 1e-6);
        EXPECT_TRUE(std::isnan(result->yaw.rmse));
        const auto missing_rate = observe(103);
        ASSERT_TRUE(missing_rate);
        EXPECT_EQ(missing_rate->rmse_count, 1U);
        EXPECT_NEAR(missing_rate->yaw.rmse, 0.005, 1e-6);
    }

    TEST_F(MonitorTest, splits_statistics_at_feedback_time_and_skips_cross_plate_interpolation) {
        const auto plan = [this](int ms, int index) {
            cmd.header.stamp = rclcpp::Time(ms * 1'000'000LL);
            return monitor.record(cmd, { cmd.exp_yaw, cmd.exp_pitch, index, index });
        };
        EXPECT_FALSE(plan(100, 0));
        EXPECT_TRUE(plan(104, 0));
        EXPECT_EQ(monitor.armor_start_ns(), 100'000'000);
        EXPECT_TRUE(plan(108, 1));
        EXPECT_TRUE(plan(112, 1));
        EXPECT_EQ(monitor.armor_start_ns(), 108'000'000);
        ASSERT_TRUE(observe(100));
        const auto before = observe(102);
        ASSERT_TRUE(before);
        EXPECT_FALSE(before->new_segment);
        EXPECT_EQ(before->plate, 0);
        EXPECT_EQ(before->rmse_count, 2U);
        EXPECT_FALSE(observe(106));
        const auto after = observe(108);
        ASSERT_TRUE(after);
        EXPECT_TRUE(after->new_segment);
        EXPECT_EQ(after->plate, 1);
        EXPECT_EQ(after->rmse_count, 1U);
        // 两次反馈之间切走再切回，也不能沿用之前的窗口。
        EXPECT_TRUE(plan(116, 2));
        EXPECT_TRUE(plan(120, 1));
        EXPECT_EQ(monitor.armor_start_ns(), 120'000'000);
        const auto returned = observe(120);
        ASSERT_TRUE(returned);
        EXPECT_TRUE(returned->new_segment);
        EXPECT_EQ(returned->rmse_count, 1U);
    }

    TEST_F(MonitorTest, waits_for_next_plan_without_extrapolating_or_reusing_stale_feedback) {
        using namespace std::chrono_literals;
        const auto received = TrackingMonitor::Time {} + 100ms;
        cmd.distance = 3.0;
        record(100);
        feedback.header.stamp = rclcpp::Time(102'000'000);
        monitor.enqueue(feedback, received);
        monitor.enqueue(feedback, received + 1ms);
        EXPECT_FALSE(monitor.next(true));
        cmd.distance = 5.0;
        record(104);
        const auto result = monitor.next(true);
        ASSERT_TRUE(result);
        EXPECT_DOUBLE_EQ(result->distance_m, 4.0);
        EXPECT_EQ(result->received, received);
        EXPECT_FALSE(monitor.next(true));

        feedback.header.stamp = rclcpp::Time(106'000'000);
        monitor.enqueue(feedback, received + 4ms);
        cmd.reference_valid = false;
        record(108);
        cmd.reference_valid = true;
        record(112);
        EXPECT_FALSE(monitor.next(true));
    }
} // namespace
} // namespace qd::auto_aim

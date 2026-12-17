#include "armor_solver/tracking_monitor.hpp"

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
            monitor.record(cmd);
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
        cmd.yaw_vel_rad_s = 1;
        record(100);
        cmd.yaw = -M_PI + 0.1;
        cmd.exp_yaw = -M_PI + 0.15;
        cmd.pitch = 0.3;
        cmd.exp_pitch = 0.4;
        cmd.yaw_vel_rad_s = 3;
        record(104);
        feedback.yaw = -M_PI + 0.01;
        feedback.pitch = 0.25;
        feedback.yaw_actual_vel_rad_s = 0.5;
        const auto result = observe(102);
        ASSERT_TRUE(result);
        const auto& s = result->sample;
        EXPECT_EQ(s.header.stamp, feedback.header.stamp);
        EXPECT_DOUBLE_EQ(s.plan_gap_ms, 4);
        EXPECT_NEAR(s.yaw_plan_error, 0.05, 1e-6);
        EXPECT_NEAR(s.yaw_error, -0.01, 1e-6);
        EXPECT_NEAR(s.yaw_total_error, 0.04, 1e-6);
        EXPECT_NEAR(s.pitch_error, -0.05, 1e-6);
        EXPECT_NEAR(s.pitch_plan_error, 0.1, 1e-6);
        EXPECT_NEAR(s.pitch_total_error, 0.05, 1e-6);
        EXPECT_DOUBLE_EQ(s.yaw_velocity_error, 1.5);
        EXPECT_NEAR(result->stats.pitch_rmse, 0.05, 1e-6);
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
        feedback.dual_yaw_feedback = true;
        feedback.mcu_timestamp = 7;
        ASSERT_TRUE(observe(101));
        EXPECT_FALSE(observe(102));
        feedback.mcu_timestamp = 8;
        EXPECT_FALSE(observe(100));
        EXPECT_FALSE(observe(101));
        const auto result = observe(104);
        ASSERT_TRUE(result);
        EXPECT_EQ(result->stats.sample_count, 2U);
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
                EXPECT_DOUBLE_EQ(r->stats.pitch_rmse, std::sqrt(2.5));
            }
            if (i == 1100) {
                EXPECT_EQ(r->stats.sample_count, 250U);
                EXPECT_DOUBLE_EQ(r->stats.pitch_rmse, 2.0);
                EXPECT_NEAR(r->stats.span_ms, 996.0, 1e-8);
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
        EXPECT_EQ(r->stats.sample_count, 1U);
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
} // namespace
} // namespace qd::auto_aim

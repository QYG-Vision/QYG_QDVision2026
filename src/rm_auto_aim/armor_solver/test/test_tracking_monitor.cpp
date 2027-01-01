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

        void record(int64_t ms, FireTolerance tolerance = {}) {
            cmd.header.stamp = rclcpp::Time(ms * 1000000);
            monitor.record(cmd, { cmd.exp_yaw, cmd.exp_pitch, 0, 0, tolerance });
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
        EXPECT_FALSE(s.tolerance.valid());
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
        EXPECT_FALSE(aligned->tolerance.valid());
    }

    TEST_F(MonitorTest, interpolates_tolerance_at_feedback_time_on_the_same_plate) {
        record(100, { 0.002, 0.006 });
        record(108, { 0.010, 0.002 });
        EXPECT_EQ(monitor.armor_start_ns(), 100'000'000);
        const auto first = observe(100);
        ASSERT_TRUE(first);
        EXPECT_TRUE(first->new_segment);
        EXPECT_DOUBLE_EQ(first->tolerance.yaw, 0.002);
        EXPECT_DOUBLE_EQ(first->tolerance.pitch, 0.006);
        const auto sample = observe(102);
        ASSERT_TRUE(sample);
        EXPECT_FALSE(sample->new_segment);
        EXPECT_TRUE(sample->tolerance.valid());
        EXPECT_DOUBLE_EQ(sample->tolerance.yaw, 0.004);
        EXPECT_DOUBLE_EQ(sample->tolerance.pitch, 0.005);
        const auto last = observe(108);
        ASSERT_TRUE(last);
        EXPECT_DOUBLE_EQ(last->tolerance.yaw, 0.010);
        EXPECT_DOUBLE_EQ(last->tolerance.pitch, 0.002);
    }

    TEST_F(MonitorTest, invalid_endpoint_blocks_tolerance_but_retains_angle_diagnostics) {
        record(100, { 0.002, 0.004 });
        const auto first = observe(100);
        ASSERT_TRUE(first);
        ASSERT_TRUE(first->tolerance.valid());
        cmd.exp_pitch = 0.04;
        record(104, { 0.003, std::numeric_limits<double>::quiet_NaN() });
        EXPECT_EQ(monitor.armor_start_ns(), 104'000'000);
        const auto before = observe(102);
        ASSERT_TRUE(before);
        EXPECT_FALSE(before->tolerance.valid());
        EXPECT_NEAR(before->pitch.err, 0.02, 1e-12);
        const auto invalid = observe(104);
        ASSERT_TRUE(invalid);
        EXPECT_TRUE(invalid->new_segment);
        EXPECT_FALSE(invalid->tolerance.valid());
        cmd.exp_pitch = 0.06;
        record(108, { 0.006, 0.008 });
        EXPECT_EQ(monitor.armor_start_ns(), 108'000'000);
        const auto after = observe(106);
        ASSERT_TRUE(after);
        EXPECT_FALSE(after->tolerance.valid());
        EXPECT_NEAR(after->pitch.err, 0.05, 1e-12);
        const auto recovered = observe(108);
        ASSERT_TRUE(recovered);
        EXPECT_TRUE(recovered->new_segment);
        EXPECT_TRUE(recovered->tolerance.valid());
        EXPECT_DOUBLE_EQ(recovered->tolerance.yaw, 0.006);
        EXPECT_DOUBLE_EQ(recovered->tolerance.pitch, 0.008);
    }

    TEST_F(MonitorTest, invalid_then_valid_between_feedback_samples_starts_a_new_segment) {
        record(100, { 0.002, 0.004 });
        ASSERT_TRUE(observe(100));
        record(104, { 0.0, 0.004 });
        record(108, { 0.002, 0.004 });
        EXPECT_EQ(monitor.armor_start_ns(), 108'000'000);
        const auto resumed = observe(108);
        ASSERT_TRUE(resumed);
        EXPECT_TRUE(resumed->new_segment);
        EXPECT_TRUE(resumed->tolerance.valid());
    }

    TEST_F(MonitorTest, prevents_mixing_plates_when_only_one_reference_switches) {
        const FireTolerance tolerance { 0.002, 0.004 };
        cmd.header.stamp = rclcpp::Time(100'000'000);
        EXPECT_FALSE(monitor.record(cmd, { 0.0, 0.0, 0, 0, tolerance }));
        cmd.header.stamp = rclcpp::Time(104'000'000);
        EXPECT_TRUE(monitor.record(cmd, { 0.0, 0.0, 1, 0, tolerance }));
        EXPECT_FALSE(observe(102));
        const auto mismatch = observe(104);
        ASSERT_TRUE(mismatch);
        EXPECT_EQ(mismatch->plate, -1);
        EXPECT_FALSE(mismatch->tolerance.valid());
        cmd.header.stamp = rclcpp::Time(108'000'000);
        EXPECT_TRUE(monitor.record(cmd, { 0.0, 0.0, 1, 1, tolerance }));
        EXPECT_EQ(monitor.armor_start_ns(), 108'000'000);
        EXPECT_FALSE(observe(106));
        const auto aligned = observe(108);
        ASSERT_TRUE(aligned);
        EXPECT_TRUE(aligned->new_segment);
        EXPECT_EQ(aligned->plate, 1);
        EXPECT_TRUE(aligned->tolerance.valid());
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
        feedback.pose_sync_status = rm_interfaces::msg::SerialReceiveData::POSE_DUPLICATE;
        EXPECT_FALSE(observe(100));
        feedback.pose_sync_status = rm_interfaces::msg::SerialReceiveData::POSE_OUT_OF_ORDER;
        EXPECT_FALSE(observe(100));
        feedback.pose_sync_status = rm_interfaces::msg::SerialReceiveData::POSE_NORMAL;
        feedback.dual_yaw_feedback = true;
        feedback.mcu_timestamp = 7;
        ASSERT_TRUE(observe(101));
        EXPECT_FALSE(observe(102));
        feedback.mcu_timestamp = 8;
        EXPECT_FALSE(observe(100));
        EXPECT_FALSE(observe(101));
        const auto result = observe(104);
        ASSERT_TRUE(result);
        EXPECT_FALSE(result->new_segment);
    }

    TEST_F(MonitorTest, limits_plan_history_and_preserves_the_segment_start) {
        record(100);
        ASSERT_TRUE(observe(100));
        for (int i = 104; i <= 1120; i += 4) {
            record(i, { 0.002, 0.004 });
        }
        EXPECT_EQ(monitor.armor_start_ns(), 104'000'000);
        EXPECT_FALSE(observe(119));
        const auto oldest = observe(120);
        ASSERT_TRUE(oldest);
        EXPECT_TRUE(oldest->new_segment);
        EXPECT_TRUE(oldest->tolerance.valid());
    }

    TEST_F(MonitorTest, separatesTargetsInvalidPlansAndDiscontinuities) {
        record(100);
        ASSERT_TRUE(observe(100));
        cmd.id = "4";
        record(104);
        EXPECT_FALSE(observe(102));
        auto r = observe(104);
        ASSERT_TRUE(r);
        EXPECT_TRUE(r->new_segment);
        EXPECT_EQ(r->id, "4");
        cmd.reference_valid = false;
        record(108);
        cmd.reference_valid = true;
        record(112);
        EXPECT_FALSE(observe(108));
        record(200);
        EXPECT_FALSE(observe(150));
        record(50);
        ASSERT_TRUE(observe(50));
        cmd.header.stamp.sec = -1;
        EXPECT_FALSE(monitor.record(cmd, { 0.0, 0.0, 0, 0 }));
        EXPECT_EQ(monitor.armor_start_ns(), 0);
        record(54);
        monitor.reset();
        EXPECT_FALSE(observe(54));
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
        const auto result = monitor.next();
        ASSERT_TRUE(result);
        EXPECT_DOUBLE_EQ(result->distance_m, 5.0);
        EXPECT_NEAR(result->yaw.err, 0.0, 1e-6);
        const auto missing_rate = observe(103);
        ASSERT_TRUE(missing_rate);
        EXPECT_NEAR(missing_rate->yaw.err, 0.005, 1e-6);
    }

    TEST_F(MonitorTest, splits_at_feedback_time_and_skips_cross_plate_interpolation) {
        const auto plan = [this](int ms, int index) {
            cmd.header.stamp = rclcpp::Time(ms * 1'000'000LL);
            const FireTolerance tolerance { 0.01, 0.02 };
            return monitor.record(cmd, { cmd.exp_yaw, cmd.exp_pitch, index, index, tolerance });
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
        EXPECT_TRUE(before->tolerance.valid());
        EXPECT_FALSE(observe(106));
        const auto after = observe(108);
        ASSERT_TRUE(after);
        EXPECT_TRUE(after->new_segment);
        EXPECT_EQ(after->plate, 1);
        EXPECT_TRUE(after->tolerance.valid());
        // 两次反馈之间切走再切回，也不能沿用之前的反馈。
        EXPECT_TRUE(plan(116, 2));
        EXPECT_TRUE(plan(120, 1));
        EXPECT_EQ(monitor.armor_start_ns(), 120'000'000);
        const auto returned = observe(120);
        ASSERT_TRUE(returned);
        EXPECT_TRUE(returned->new_segment);
        EXPECT_TRUE(returned->tolerance.valid());
    }

    TEST_F(MonitorTest, current_segment_decides_without_a_fixed_guard_or_old_plate_feedback) {
        using namespace std::chrono_literals;
        const auto origin = TrackingMonitor::Time {};
        const auto plan = [&](int ms, int plate) {
            cmd.header.stamp = rclcpp::Time(ms * 1'000'000LL);
            monitor.record(cmd, { 0.0, 0.0, plate, plate, { 0.01, 0.02 } });
        };
        const auto decide = [&](const TrackingMonitor::Result& result, int ms) {
            const auto sample = monitor.fire_sample(
                result, ms * 1'000'000LL, origin + std::chrono::milliseconds(ms)
            );
            return evaluate_fire(nullptr, sample, 20.0, HeatStatus::NORMAL, 0.0, {});
        };
        cmd.yaw = 0.3; // 云台贴合独立评价角，偏离规划角，不影响实时容差。
        plan(100, 0);
        feedback.header.stamp = cmd.header.stamp;
        monitor.enqueue(feedback, origin + 101ms);
        const auto a = monitor.next();
        ASSERT_TRUE(a);
        EXPECT_EQ(decide(*a, 102).reason, nullptr);
        EXPECT_EQ(decide(*a, 102).feed_hz, 20);
        plan(104, 1);
        EXPECT_FALSE(decide(*a, 105).tolerance_fire);
        plan(108, 0);
        EXPECT_FALSE(decide(*a, 109).tolerance_fire);
        EXPECT_EQ(decide(*a, 109).feed_hz, 0);
        feedback.header.stamp = cmd.header.stamp;
        monitor.enqueue(feedback, origin + 109ms);
        const auto resumed = monitor.next();
        ASSERT_TRUE(resumed);
        EXPECT_EQ(decide(*resumed, 110).reason, nullptr);
        EXPECT_STREQ(decide(*resumed, 128).reason, "feedback_timeout");
        monitor.reset();
        EXPECT_FALSE(decide(*resumed, 110).tolerance_fire);
    }

    TEST_F(MonitorTest, waits_for_next_plan_without_extrapolating_or_reusing_stale_feedback) {
        using namespace std::chrono_literals;
        const auto received = TrackingMonitor::Time {} + 100ms;
        cmd.distance = 3.0;
        record(100, { 0.002, 0.004 });
        feedback.header.stamp = rclcpp::Time(102'000'000);
        monitor.enqueue(feedback, received);
        monitor.enqueue(feedback, received + 1ms);
        feedback.header.stamp = rclcpp::Time(101'000'000);
        monitor.enqueue(feedback, received + 2ms);
        EXPECT_FALSE(monitor.next());
        cmd.distance = 5.0;
        record(104, { 0.004, 0.006 });
        const auto result = monitor.next();
        ASSERT_TRUE(result);
        EXPECT_DOUBLE_EQ(result->distance_m, 4.0);
        EXPECT_DOUBLE_EQ(result->tolerance.yaw, 0.003);
        EXPECT_DOUBLE_EQ(result->tolerance.pitch, 0.005);
        EXPECT_EQ(result->received, received);
        EXPECT_EQ(rclcpp::Time(result->header.stamp).nanoseconds(), 102'000'000);
        monitor.enqueue(feedback, received + 3ms);
        EXPECT_FALSE(monitor.has_ready_feedback());
        EXPECT_FALSE(monitor.next());

        feedback.header.stamp = rclcpp::Time(106'000'000);
        monitor.enqueue(feedback, received + 4ms);
        cmd.reference_valid = false;
        record(108);
        cmd.reference_valid = true;
        record(112);
        EXPECT_FALSE(monitor.next());
    }
} // namespace
} // namespace qd::auto_aim

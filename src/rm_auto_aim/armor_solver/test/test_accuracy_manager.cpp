#include "armor_solver/accuracy_manager.hpp"

#include "armor_solver/debug_curves.hpp"

#include <chrono>
#include <cmath>
#include <cstdint>
#include <limits>

#include <gtest/gtest.h>
#include <rclcpp/time.hpp>

namespace qd::auto_aim {
namespace {
    using namespace std::chrono_literals;

    struct AccuracyTest: ::testing::Test {
        AccuracyManager manager;
        AccuracyConfig config;
        TrackingMonitor::Result sample;
        int32_t armor_index = 0;
        double extra_yaw = 0.0;

        /** @brief 初始化同一目标、同一坐标系的反馈序列。 */
        void SetUp() override {
            manager.configure(config);
            sample.header.frame_id = "odom";
            sample.id = "3";
        }

        /**
         * @brief 用相同的时间增量推进反馈采样和本机接收时钟。
         * @param ms 采样时刻，单位 ms。
         * @param distance_m 同时刻的目标距离，单位 m。
         * @return 本次反馈的误差统计，无效反馈返回空。
         */
        auto observe(int64_t ms, double distance_m = 4.0) {
            sample.header.stamp = rclcpp::Time(ms * 1'000'000);
            sample.received = AccuracyManager::Time {} + std::chrono::milliseconds(ms);
            sample.plate = armor_index;
            sample.distance_m = distance_m;
            sample.yaw.mpc_ref = sample.yaw.err + extra_yaw;
            sample.pitch.mpc_ref = sample.pitch.err;
            return manager.observe(sample) ? manager.current(ms * 1'000'000) : nullptr;
        }
    };

    TEST_F(AccuracyTest, fires_on_latest_sample_only_for_current_plate) {
        const auto* first = observe(100);
        ASSERT_NE(first, nullptr);
        EXPECT_DOUBLE_EQ(first->span_ms, 0.0);
        EXPECT_EQ(fire_block_reason(true, true, true, first, "waiting"), nullptr);
        EXPECT_STREQ(
            fire_block_reason(true, true, true, manager.current(101'000'000), "waiting"),
            "waiting"
        );
        sample.yaw.err = 0.1;
        EXPECT_STREQ(fire_block_reason(true, true, true, observe(105), "waiting"), "yaw_error");
        sample.yaw.err = 0.0;
        EXPECT_EQ(fire_block_reason(true, true, true, observe(110), "waiting"), nullptr);
        ASSERT_TRUE(manager.expire(AccuracyManager::Time {} + 160ms, 160'000'000));
        EXPECT_STREQ(
            fire_block_reason(true, true, true, manager.current(100'000'000), "timeout"),
            "timeout"
        );
    }

    TEST_F(AccuracyTest, scales_both_angle_limits_with_distance) {
        sample.yaw.err = -0.008;
        sample.pitch.err = 0.004;
        const auto near_sample = observe(100);
        ASSERT_TRUE(near_sample);
        EXPECT_DOUBLE_EQ(near_sample->yaw_err, -0.008);
        EXPECT_DOUBLE_EQ(near_sample->distance_m, 4.0);
        EXPECT_NEAR(near_sample->yaw_limit, std::atan(40.0 / 4000.0), 1e-12);
        EXPECT_NEAR(near_sample->pitch_limit, std::atan(20.0 / 4000.0), 1e-12);
        EXPECT_TRUE(near_sample->yaw_ok && near_sample->pitch_ok);

        const auto far_sample = observe(105, 8.0);
        ASSERT_TRUE(far_sample);
        EXPECT_FALSE(far_sample->yaw_ok);
        EXPECT_FALSE(far_sample->pitch_ok);
        EXPECT_NEAR(far_sample->rms, std::hypot(0.008, 0.004), 1e-12);
    }

    TEST_F(AccuracyTest, reports_signed_mm_at_the_aligned_distance_and_hides_missing_values) {
        rm_interfaces::msg::SolverDebug msg;
        sample.yaw.err = M_PI / 360.0;
        sample.pitch.err = -M_PI / 360.0;
        const auto* value = observe(100, 5.0);
        ASSERT_NE(value, nullptr);
        fill_accuracy_debug(msg, value);
        EXPECT_DOUBLE_EQ(msg.distance, 5.0);
        EXPECT_NEAR(msg.yaw_err, 0.5, 1e-12);
        EXPECT_NEAR(msg.pitch_err, -0.5, 1e-12);
        EXPECT_NEAR(msg.yaw_mm, 43.63434, 1e-5);
        EXPECT_NEAR(msg.pitch_mm, -43.63434, 1e-5);
        EXPECT_NEAR(msg.yaw_limit, std::atan(0.04 / 5.0) * 180.0 / M_PI, 1e-12);
        EXPECT_NEAR(msg.rms, std::sqrt(0.5), 1e-12);
        EXPECT_NEAR(msg.bias, msg.rms, 1e-12);
        EXPECT_DOUBLE_EQ(msg.jitter, 0.0);
        EXPECT_NEAR(msg.pitch_mean, -0.5, 1e-12);
        EXPECT_NEAR(msg.yaw_mean, 0.5, 1e-12);
        EXPECT_DOUBLE_EQ(msg.rms_span_ms, 0.0);

        fill_accuracy_debug(msg, manager.current(101'000'000));
        EXPECT_TRUE(std::isnan(msg.yaw_err));
        EXPECT_TRUE(std::isnan(msg.pitch_mm));
        EXPECT_TRUE(std::isnan(msg.rms));
        sample.yaw.err = M_PI;
        fill_accuracy_debug(msg, observe(105));
        EXPECT_TRUE(std::isnan(msg.yaw_mm));
    }

    TEST_F(AccuracyTest, keeps_original_interlock_independent_from_rms) {
        // 独立期望已跟上，MPC 参考仍超限，不能由小 RMS 绕过原联锁。
        extra_yaw = 0.03;
        const auto* lead = observe(100);
        ASSERT_TRUE(lead);
        EXPECT_DOUBLE_EQ(lead->rms, 0.0);
        EXPECT_STREQ(fire_block_reason(true, true, true, lead, "waiting"), "yaw_error");

        // 同一时刻联锁角差归零，统计仍能看到独立期望与反馈之间的偏差。
        sample.yaw.err = -extra_yaw;
        const auto* aligned = observe(110);
        ASSERT_TRUE(aligned);
        EXPECT_EQ(fire_block_reason(true, true, true, aligned, "waiting"), nullptr);
        EXPECT_NEAR(aligned->rms, 0.03, 1e-12);
        EXPECT_NEAR(aligned->yaw_mean, -0.03, 1e-12);
        EXPECT_STREQ(fire_block_reason(true, true, false, aligned, "waiting"), "mpc_hold");
    }

    TEST_F(AccuracyTest, requires_both_axes_and_includes_exact_limits) {
        const auto limits = observe(100);
        ASSERT_TRUE(limits);
        sample.yaw.err = limits->yaw_limit;
        sample.pitch.err = -limits->pitch_limit;
        const auto exact = observe(105);
        ASSERT_TRUE(exact);
        EXPECT_TRUE(exact->yaw_ok && exact->pitch_ok);

        sample.pitch.err = -0.006;
        const auto pitch_miss = observe(110);
        ASSERT_TRUE(pitch_miss);
        EXPECT_TRUE(pitch_miss->yaw_ok);
        EXPECT_FALSE(pitch_miss->pitch_ok);

        sample.pitch.err = 0.0;
        sample.yaw.err = -0.011;
        const auto yaw_miss = observe(115);
        ASSERT_TRUE(yaw_miss);
        EXPECT_FALSE(yaw_miss->yaw_ok);
        EXPECT_TRUE(yaw_miss->pitch_ok);
    }

    TEST_F(AccuracyTest, same_rms_for_constant_bias_and_alternating_error) {
        const double angle = 0.2 * M_PI / 180.0;
        sample.yaw.err = angle;
        const auto* first = observe(100);
        ASSERT_TRUE(first);
        const auto reference = *first;
        EXPECT_DOUBLE_EQ(reference.yaw_mean, angle);
        EXPECT_DOUBLE_EQ(reference.jitter, 0.0);
        for (int i = 1; i <= 20; ++i) {
            sample.yaw.err = i % 2 == 0 ? angle : -angle;
            ASSERT_TRUE(observe(100 + i * 5));
        }
        const auto* s = manager.current(100'000'000);
        ASSERT_TRUE(s);
        EXPECT_NEAR(s->bias, 0.0, 1e-12);
        EXPECT_NEAR(s->jitter, angle, 1e-12);
        EXPECT_NEAR(s->rms, reference.rms, 1e-12);
    }

    TEST_F(AccuracyTest, weights_irregular_feedback_and_clips_the_oldest_interval) {
        config.statistics_window_ms = 40;
        ASSERT_TRUE(manager.configure(config));
        ASSERT_TRUE(observe(100));
        sample.yaw.err = 0.01;
        ASSERT_TRUE(observe(130));
        sample.yaw.err = 0.0;
        sample.pitch.err = -0.02;
        const auto* s = observe(160);
        ASSERT_TRUE(s);
        // (120, 130] 是水平偏差，(130, 160] 是垂直偏差。
        EXPECT_DOUBLE_EQ(s->span_ms, 40.0);
        EXPECT_NEAR(s->yaw_mean, 0.0025, 1e-12);
        EXPECT_NEAR(s->pitch_mean, -0.015, 1e-12);
        EXPECT_NEAR(s->rms, std::sqrt(0.25 * 0.0001 + 0.75 * 0.0004), 1e-12);
        EXPECT_NEAR(s->rms * s->rms, s->bias * s->bias + s->jitter * s->jitter, 1e-12);
        s = observe(170);
        ASSERT_TRUE(s);
        EXPECT_NEAR(s->yaw_mean, 0.0, 1e-12);
        EXPECT_NEAR(s->pitch_mean, -0.02, 1e-12);
    }

    TEST_F(AccuracyTest, ignores_duplicate_out_of_order_and_invalid_samples) {
        ASSERT_TRUE(observe(100));
        EXPECT_FALSE(observe(100));
        EXPECT_FALSE(observe(99));
        const auto next = observe(105);
        ASSERT_TRUE(next);
        EXPECT_EQ(next->span_ms, 5.0);
        EXPECT_FALSE(observe(110, 0.0));
        EXPECT_FALSE(observe(115, -1.0));
        EXPECT_FALSE(observe(120, std::numeric_limits<double>::infinity()));
        sample.pitch.err = std::numeric_limits<double>::quiet_NaN();
        EXPECT_FALSE(observe(125));
    }

    TEST_F(AccuracyTest, separates_armor_target_and_frame) {
        ASSERT_TRUE(observe(100));
        armor_index = 1;
        sample.yaw.err = 0.1;
        const auto switched = observe(105);
        ASSERT_TRUE(switched);
        EXPECT_EQ(manager.current(105'000'000), switched);
        EXPECT_EQ(manager.current(106'000'000), nullptr);
        EXPECT_EQ(switched->span_ms, 0.0);
        EXPECT_DOUBLE_EQ(switched->rms, 0.1);
        sample.id = "4";
        const auto new_target = observe(110);
        ASSERT_TRUE(new_target);
        EXPECT_EQ(new_target->span_ms, 0.0);
        sample.header.frame_id = "map";
        const auto new_frame = observe(115);
        ASSERT_TRUE(new_frame);
        EXPECT_EQ(new_frame->span_ms, 0.0);
    }

    TEST_F(AccuracyTest, starts_a_new_window_when_returning_to_the_same_plate) {
        sample.yaw.err = 0.03;
        ASSERT_TRUE(observe(100));
        ASSERT_TRUE(observe(110));
        sample.yaw.err = 0.0;
        sample.new_segment = true;
        const auto* current = observe(120);
        ASSERT_TRUE(current);
        EXPECT_DOUBLE_EQ(current->span_ms, 0.0);
        EXPECT_DOUBLE_EQ(current->rms, 0.0);
        armor_index = -1;
        EXPECT_FALSE(observe(130));
        EXPECT_EQ(manager.current(130'000'000), nullptr);
    }

    TEST_F(AccuracyTest, resets_only_when_configuration_changes) {
        sample.yaw.err = 0.008;
        ASSERT_TRUE(observe(100));
        manager.configure(config);
        const auto unchanged = observe(105);
        ASSERT_TRUE(unchanged);
        EXPECT_EQ(unchanged->span_ms, 5.0);
        config.horizontal_tolerance_mm = 20.0;
        manager.configure(config);
        const auto updated = observe(110);
        ASSERT_TRUE(updated);
        EXPECT_EQ(updated->span_ms, 0.0);
        EXPECT_FALSE(updated->yaw_ok && updated->pitch_ok);
        manager.reset();
        const auto restarted = observe(100);
        ASSERT_TRUE(restarted);
        EXPECT_EQ(restarted->span_ms, 0.0);
        EXPECT_FALSE(restarted->yaw_ok && restarted->pitch_ok);
    }

    TEST_F(AccuracyTest, expires_when_sample_age_expires_before_receive_timeout) {
        for (int ms = 100; ms <= 200; ms += 10) {
            ASSERT_TRUE(observe(ms));
        }
        EXPECT_FALSE(manager.expire(AccuracyManager::Time {} + 210ms, 249'999'999));
        EXPECT_TRUE(manager.expire(AccuracyManager::Time {} + 211ms, 250'000'000));
    }

    TEST_F(AccuracyTest, expires_at_timeout_without_new_feedback) {
        ASSERT_TRUE(observe(100));
        EXPECT_FALSE(manager.expire(AccuracyManager::Time {} + 149ms, 100'000'000));
        EXPECT_TRUE(manager.expire(AccuracyManager::Time {} + 150ms, 100'000'000));
        const auto fresh = observe(155);
        ASSERT_TRUE(fresh);
        EXPECT_EQ(fresh->span_ms, 0.0);
        EXPECT_DOUBLE_EQ(fresh->rms, 0.0);
    }
} // namespace
} // namespace qd::auto_aim

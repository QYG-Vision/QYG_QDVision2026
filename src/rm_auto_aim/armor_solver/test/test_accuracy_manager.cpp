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
            config.feedback_timeout_ms = 50.0;
            ASSERT_TRUE(manager.configure(config));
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

    TEST_F(AccuracyTest, evaluates_the_first_sample_only_for_the_current_plate) {
        const auto* first = observe(100);
        ASSERT_NE(first, nullptr);
        EXPECT_DOUBLE_EQ(first->span_ms, 0.0);
        EXPECT_STREQ(
            fire_block_reason(true, true, true, first, config.rms_limit_deg, "waiting"),
            "rms_limit_unset"
        );
        EXPECT_EQ(fire_block_reason(true, true, true, first, 1.0, "waiting"), nullptr);
        EXPECT_STREQ(
            fire_block_reason(true, true, true, manager.current(101'000'000), 1.0, "waiting"),
            "waiting"
        );
        ASSERT_TRUE(manager.expire(AccuracyManager::Time {} + 150ms, 150'000'000));
        EXPECT_STREQ(
            fire_block_reason(true, true, true, manager.current(100'000'000), 1.0, "timeout"),
            "timeout"
        );
    }

    TEST_F(AccuracyTest, uses_the_combined_angular_rms_at_any_distance) {
        sample.yaw.err = -0.8 * M_PI / 180.0;
        sample.pitch.err = 0.8 * M_PI / 180.0;
        for (int distance_m: { 1, 8 }) {
            const auto* value = observe(100 + distance_m, distance_m);
            ASSERT_TRUE(value);
            EXPECT_NEAR(value->rms, std::hypot(sample.yaw.err, sample.pitch.err), 1e-12);
            EXPECT_STREQ(fire_block_reason(true, true, true, value, 1.0, "waiting"), "rms_error");
            EXPECT_EQ(fire_block_reason(true, true, true, value, 1.2, "waiting"), nullptr);
        }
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

    TEST_F(AccuracyTest, uses_the_evaluation_error_independently_of_mpc_lead) {
        extra_yaw = 0.03;
        const auto* lead = observe(100);
        ASSERT_TRUE(lead);
        EXPECT_DOUBLE_EQ(lead->yaw_err, 0.0);
        EXPECT_DOUBLE_EQ(lead->rms, 0.0);
        EXPECT_EQ(fire_block_reason(true, true, true, lead, 1.0, "waiting"), nullptr);

        sample.yaw.err = -extra_yaw;
        const auto* aligned = observe(110);
        ASSERT_TRUE(aligned);
        EXPECT_DOUBLE_EQ(aligned->yaw_err, -0.03);
        EXPECT_NEAR(aligned->rms, 0.03, 1e-12);
        EXPECT_NEAR(aligned->yaw_mean, -0.03, 1e-12);
        EXPECT_STREQ(fire_block_reason(true, true, true, aligned, 1.0, "waiting"), "rms_error");
    }

    TEST_F(AccuracyTest, a_zero_error_sample_does_not_clear_a_large_window_error) {
        ASSERT_TRUE(observe(100));
        sample.yaw.err = 2.0 * M_PI / 180.0;
        ASSERT_TRUE(observe(120));
        sample.yaw.err = 0.0;
        const auto* value = observe(140);
        ASSERT_TRUE(value);
        EXPECT_DOUBLE_EQ(value->yaw_err, 0.0);
        EXPECT_NEAR(value->rms, std::sqrt(2.0) * M_PI / 180.0, 1e-12);
        EXPECT_STREQ(fire_block_reason(true, true, true, value, 1.0, "waiting"), "rms_error");
    }

    TEST_F(AccuracyTest, a_short_spike_does_not_block_when_the_window_rms_is_low) {
        ASSERT_TRUE(observe(100));
        ASSERT_TRUE(observe(139));
        sample.pitch.err = -2.0 * M_PI / 180.0;
        const auto* value = observe(140);
        ASSERT_TRUE(value);
        EXPECT_DOUBLE_EQ(value->pitch_err, sample.pitch.err);
        EXPECT_NEAR(value->rms, std::abs(sample.pitch.err) / std::sqrt(40.0), 1e-12);
        EXPECT_EQ(fire_block_reason(true, true, true, value, 1.0, "waiting"), nullptr);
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

    TEST_F(AccuracyTest, keeps_the_window_across_limit_changes_and_resets_on_timing_changes) {
        sample.yaw.err = 0.008;
        ASSERT_TRUE(observe(100));
        ASSERT_TRUE(observe(105));
        config.rms_full_deg = 0.1;
        config.rms_min_deg = 0.3;
        config.rms_limit_deg = 0.5;
        ASSERT_TRUE(manager.configure(config));
        const auto* value = manager.current(100'000'000);
        ASSERT_TRUE(value);
        EXPECT_DOUBLE_EQ(value->span_ms, 5.0);
        EXPECT_EQ(
            fire_block_reason(true, true, true, value, config.rms_limit_deg, "waiting"), nullptr
        );

        config.statistics_window_ms = 60.0;
        ASSERT_TRUE(manager.configure(config));
        EXPECT_FALSE(manager.has_sample());
        ASSERT_TRUE(observe(110));
        config.feedback_timeout_ms = 60.0;
        ASSERT_TRUE(manager.configure(config));
        EXPECT_FALSE(manager.has_sample());
    }

    TEST_F(AccuracyTest, maps_only_the_middle_interval_and_includes_the_limit) {
        config.rms_full_deg = 0.25;
        config.rms_min_deg = 0.75;
        config.rms_limit_deg = 1.0;
        ASSERT_TRUE(manager.configure(config));
        AccuracySample stats;
        stats.window_full = true;
        const auto rate = [&](double degrees) {
            stats.rms = degrees * M_PI / 180.0;
            return manager.feed_rate(stats);
        };
        EXPECT_EQ(rate(0.0).requested_hz, 20);
        EXPECT_EQ(rate(0.25).requested_hz, 20);
        EXPECT_NEAR(rate(0.5).target_hz, 5.75, 1e-10);
        EXPECT_EQ(rate(0.5).requested_hz, 6);
        EXPECT_EQ(rate(0.75).requested_hz, 1);
        EXPECT_EQ(rate(0.9).requested_hz, 1);
        EXPECT_EQ(rate(1.0).requested_hz, 1);
        EXPECT_EQ(fire_block_reason(true, true, true, &stats, 1.0, "waiting"), nullptr);
        EXPECT_EQ(rate(1.001).requested_hz, 0);
        EXPECT_EQ(rate(std::numeric_limits<double>::quiet_NaN()).requested_hz, 0);
    }

    TEST_F(AccuracyTest, requests_minimum_until_ready_then_applies_new_rates_immediately) {
        config.statistics_window_ms = 40.0;
        config.rms_full_deg = 0.2;
        config.rms_min_deg = 0.8;
        config.rms_limit_deg = 1.0;
        config.min_feed_rate_hz = 2;
        ASSERT_TRUE(manager.configure(config));
        ASSERT_TRUE(observe(100));
        const auto request = [&]() {
            return manager.feed_rate(*manager.current(100'000'000)).requested_hz;
        };
        EXPECT_EQ(request(), 2);
        ASSERT_TRUE(observe(120));
        EXPECT_EQ(request(), 2);
        ASSERT_TRUE(observe(140));
        EXPECT_EQ(request(), 20);
        config.max_feed_rate_hz = 12;
        ASSERT_TRUE(manager.configure(config));
        EXPECT_EQ(request(), 12);
        sample.new_segment = true;
        ASSERT_TRUE(observe(145));
        EXPECT_EQ(request(), 2);
        config.rms_limit_deg = 0.0;
        ASSERT_TRUE(manager.configure(config));
        EXPECT_EQ(request(), 0);
    }

    TEST_F(AccuracyTest, short_window_can_fill_in_one_feedback_interval) {
        config.statistics_window_ms = 10.0;
        config.rms_full_deg = 0.2;
        config.rms_min_deg = 0.8;
        config.rms_limit_deg = 1.0;
        ASSERT_TRUE(manager.configure(config));
        const auto* first = observe(100);
        ASSERT_TRUE(first);
        EXPECT_EQ(manager.feed_rate(*first).requested_hz, 1);
        const auto* full = observe(110);
        ASSERT_TRUE(full);
        EXPECT_EQ(manager.feed_rate(*full).requested_hz, 20);
        sample.pitch.err = M_PI / 180.0 * 0.9;
        const auto* low = observe(120);
        ASSERT_TRUE(low);
        EXPECT_EQ(manager.feed_rate(*low).requested_hz, 1);
    }

    TEST_F(AccuracyTest, rejects_overlapping_thresholds_and_invalid_rates) {
        config.rms_limit_deg = 1.0;
        EXPECT_FALSE(manager.configure(config));
        config.rms_full_deg = config.rms_min_deg = 0.5;
        EXPECT_FALSE(manager.configure(config));
        config.rms_min_deg = 1.0;
        EXPECT_FALSE(manager.configure(config));
        config.rms_min_deg = 0.75;
        config.min_feed_rate_hz = 0;
        EXPECT_FALSE(manager.configure(config));
        config.min_feed_rate_hz = 2;
        config.max_feed_rate_hz = 1;
        EXPECT_FALSE(manager.configure(config));
        config.max_feed_rate_hz = 21;
        EXPECT_FALSE(manager.configure(config));
    }

    TEST_F(AccuracyTest, rejects_invalid_limits_without_losing_statistics) {
        ASSERT_TRUE(observe(100));
        for (double limit: { -1.0, 181.0, std::numeric_limits<double>::quiet_NaN() }) {
            config.rms_limit_deg = limit;
            EXPECT_FALSE(manager.configure(config));
            EXPECT_TRUE(manager.has_sample());
        }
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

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
            return manager.observe(sample) ? manager.current(ms * 1'000'000) : nullptr;
        }
    };

    TEST_F(AccuracyTest, combines_axes_without_distance_or_double_counting_bias) {
        sample.yaw.err = 0.12 * M_PI / 180.0;
        sample.pitch.err = -0.16 * M_PI / 180.0;
        for (int ms = 100; ms <= 1000; ms += 10) {
            const auto* s = observe(ms, ms < 400 ? 2.0 : 8.0);
            ASSERT_TRUE(s);
            EXPECT_NEAR(s->target_hz, 10.0, 1e-10);
            EXPECT_NEAR(s->bias, 0.2 * M_PI / 180.0, 1e-12);
            EXPECT_NEAR(s->rms, s->bias, 1e-12);
            EXPECT_NEAR(s->jitter, 0.0, 1e-9);
        }
        EXPECT_EQ(manager.feed_rate_hz(100'000'000), 10U);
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
        ASSERT_TRUE(s && s->ready);
        EXPECT_NEAR(s->bias, 0.0, 1e-12);
        EXPECT_NEAR(s->jitter, angle, 1e-12);
        EXPECT_NEAR(s->rms, reference.rms, 1e-12);
        EXPECT_NEAR(s->target_hz, reference.target_hz, 1e-10);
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
        ASSERT_TRUE(s && s->ready);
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

    TEST_F(AccuracyTest, reports_degrees_and_hides_unavailable_statistics) {
        rm_interfaces::msg::SolverDebug msg;
        sample.yaw.err = M_PI / 360.0;
        sample.pitch.err = -M_PI / 360.0;
        const auto* value = observe(100, 5.0);
        ASSERT_TRUE(value);
        fill_accuracy_debug(msg, value);
        EXPECT_DOUBLE_EQ(msg.distance, 5.0);
        EXPECT_NEAR(msg.yaw_mean, 0.5, 1e-12);
        EXPECT_NEAR(msg.pitch_mean, -0.5, 1e-12);
        EXPECT_NEAR(msg.yaw_mm, 43.63434, 1e-5);
        EXPECT_NEAR(msg.pitch_mm, -43.63434, 1e-5);
        EXPECT_NEAR(msg.rms, std::sqrt(0.5), 1e-12);
        EXPECT_DOUBLE_EQ(msg.bias, msg.rms);
        EXPECT_DOUBLE_EQ(msg.jitter, 0.0);
        EXPECT_DOUBLE_EQ(msg.rms_span_ms, 0.0);
        EXPECT_DOUBLE_EQ(msg.feed_target, value->target_hz);
        fill_accuracy_debug(msg, manager.current(101'000'000));
        EXPECT_TRUE(std::isnan(msg.rms));
        EXPECT_TRUE(std::isnan(msg.yaw_mean));
        EXPECT_TRUE(std::isnan(msg.pitch_mean));
        EXPECT_TRUE(std::isnan(msg.pitch_mm));
        EXPECT_TRUE(std::isnan(msg.feed_target));
        sample.yaw.err = M_PI;
        fill_accuracy_debug(msg, observe(105));
        EXPECT_TRUE(std::isnan(msg.yaw_mm));
    }

    TEST_F(AccuracyTest, ignores_duplicate_out_of_order_and_invalid_samples) {
        ASSERT_TRUE(observe(100));
        EXPECT_FALSE(observe(100));
        EXPECT_FALSE(observe(99));
        const auto next = observe(105);
        ASSERT_TRUE(next);
        EXPECT_DOUBLE_EQ(next->span_ms, 5.0);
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
        EXPECT_DOUBLE_EQ(switched->span_ms, 0.0);
        EXPECT_DOUBLE_EQ(switched->rms, 0.1);
        EXPECT_EQ(manager.feed_rate_hz(105'000'000), 0U);
        sample.id = "4";
        const auto new_target = observe(110);
        ASSERT_TRUE(new_target);
        EXPECT_DOUBLE_EQ(new_target->span_ms, 0.0);
        sample.header.frame_id = "map";
        const auto new_frame = observe(115);
        ASSERT_TRUE(new_frame);
        EXPECT_DOUBLE_EQ(new_frame->span_ms, 0.0);
    }

    TEST_F(AccuracyTest, resets_only_when_configuration_changes) {
        sample.yaw.err = 0.008;
        ASSERT_TRUE(observe(100));
        manager.configure(config);
        const auto unchanged = observe(105);
        ASSERT_TRUE(unchanged);
        EXPECT_DOUBLE_EQ(unchanged->span_ms, 5.0);
        config.half_rate_rms_deg = 0.0;
        EXPECT_FALSE(manager.configure(config));
        EXPECT_NE(manager.current(100'000'000), nullptr);
        config.half_rate_rms_deg = 0.4;
        ASSERT_TRUE(manager.configure(config));
        EXPECT_EQ(manager.current(100'000'000), nullptr);
        const auto updated = observe(110);
        ASSERT_TRUE(updated);
        EXPECT_DOUBLE_EQ(updated->span_ms, 0.0);
        const double target = updated->target_hz;
        manager.reset();
        const auto restarted = observe(100);
        ASSERT_TRUE(restarted);
        EXPECT_DOUBLE_EQ(restarted->span_ms, 0.0);
        EXPECT_DOUBLE_EQ(restarted->target_hz, target);
    }

    TEST_F(AccuracyTest, ramps_on_fresh_feedback_and_caps_immediately) {
        constexpr int64_t START_NS = 100'000'000;
        EXPECT_EQ(manager.feed_rate_hz(START_NS), 0U);
        for (int ms = 100; ms < 200; ms += 5) {
            ASSERT_TRUE(observe(ms));
            EXPECT_EQ(manager.feed_rate_hz(START_NS), 3U);
        }
        ASSERT_TRUE(observe(200));
        EXPECT_EQ(manager.feed_rate_hz(START_NS), 3U);
        ASSERT_TRUE(observe(205));
        const auto first_rate = manager.feed_rate_hz(START_NS);
        EXPECT_GT(first_rate, 3U);
        EXPECT_LT(first_rate, 20U);
        EXPECT_EQ(manager.feed_rate_hz(START_NS), first_rate);
        EXPECT_EQ(manager.feed_rate_hz(0), 0U);
        EXPECT_EQ(manager.feed_rate_hz(206'000'000), 0U);

        for (int ms = 210; ms <= 800; ms += 5) {
            ASSERT_TRUE(observe(ms));
        }
        EXPECT_EQ(manager.feed_rate_hz(START_NS), 20U);
        sample.pitch.err = 0.2;
        ASSERT_TRUE(observe(805));
        EXPECT_EQ(manager.feed_rate_hz(START_NS), 0U);
    }

    TEST_F(AccuracyTest, ramp_uses_only_elapsed_time_after_warmup) {
        for (const int step_ms: { 5, 10, 17, 40 }) {
            manager.reset();
            for (int ms = 100; ms < 230; ms += step_ms) {
                ASSERT_TRUE(observe(ms));
            }
            ASSERT_TRUE(observe(230));
            // 满窗后共升速 30 ms，起步 3，目标 20，时间常数为 100 ms。
            EXPECT_EQ(manager.feed_rate_hz(100'000'000), std::lround(20.0 - 17.0 * std::exp(-0.3)));
        }
    }

    TEST_F(AccuracyTest, plate_switch_waits_for_feedback_and_retains_only_the_rate) {
        for (int ms = 100; ms <= 800; ms += 10) {
            ASSERT_TRUE(observe(ms));
        }
        EXPECT_EQ(manager.feed_rate_hz(100'000'000), 20U);
        EXPECT_EQ(manager.feed_rate_hz(810'000'000), 0U);
        armor_index = 1;
        sample.yaw.err = 0.1 * M_PI / 180.0;
        const auto* switched = observe(810);
        ASSERT_TRUE(switched);
        EXPECT_DOUBLE_EQ(switched->span_ms, 0.0);
        EXPECT_DOUBLE_EQ(switched->yaw_mean, sample.yaw.err);
        EXPECT_EQ(manager.feed_rate_hz(810'000'000), 16U);
        ASSERT_TRUE(observe(820));
        // 两次反馈之间切走又切回同一板位，也要清除旧统计。
        sample.new_segment = true;
        sample.yaw.err = 0.0;
        const auto* returned = observe(830);
        ASSERT_TRUE(returned);
        EXPECT_DOUBLE_EQ(returned->rms, 0.0);
        EXPECT_EQ(manager.feed_rate_hz(830'000'000), 16U);
        sample.id = "5";
        ASSERT_TRUE(observe(840));
        EXPECT_EQ(manager.feed_rate_hz(840'000'000), 3U);
    }

    TEST_F(AccuracyTest, drops_rate_when_sample_age_expires_before_receive_timeout) {
        for (int ms = 100; ms <= 200; ms += 10) {
            ASSERT_TRUE(observe(ms));
        }
        EXPECT_GT(manager.feed_rate_hz(100'000'000), 0U);
        EXPECT_FALSE(manager.expire(AccuracyManager::Time {} + 210ms, 249'999'999));
        EXPECT_TRUE(manager.expire(AccuracyManager::Time {} + 211ms, 250'000'000));
        EXPECT_EQ(manager.feed_rate_hz(100'000'000), 0U);
    }

    TEST_F(AccuracyTest, expires_at_timeout_without_new_feedback) {
        ASSERT_TRUE(observe(100));
        EXPECT_FALSE(manager.expire(AccuracyManager::Time {} + 149ms, 100'000'000));
        EXPECT_TRUE(manager.expire(AccuracyManager::Time {} + 150ms, 100'000'000));
        const auto fresh = observe(155);
        ASSERT_TRUE(fresh);
        EXPECT_DOUBLE_EQ(fresh->span_ms, 0.0);
        EXPECT_FALSE(fresh->ready);
    }
} // namespace
} // namespace qd::auto_aim

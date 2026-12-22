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
        EXPECT_DOUBLE_EQ(far_sample->ratio, 0.5);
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
        EXPECT_TRUE(std::isnan(msg.accuracy));

        fill_accuracy_debug(msg, manager.current(101'000'000));
        EXPECT_TRUE(std::isnan(msg.yaw_err));
        EXPECT_TRUE(std::isnan(msg.pitch_mm));
        EXPECT_TRUE(std::isnan(msg.accuracy));
        sample.yaw.err = M_PI;
        fill_accuracy_debug(msg, observe(105));
        EXPECT_TRUE(std::isnan(msg.yaw_mm));
    }

    TEST_F(AccuracyTest, distinguishes_zero_percent_from_warming_up_and_expired_feedback) {
        rm_interfaces::msg::SolverDebug msg;
        sample.yaw.err = 0.1;
        ASSERT_TRUE(observe(100));
        fill_accuracy_debug(msg, manager.current(100'000'000));
        EXPECT_TRUE(std::isnan(msg.accuracy));
        EXPECT_EQ(manager.feed_rate_hz(100'000'000), 0U);

        for (int ms = 110; ms <= 200; ms += 10) {
            ASSERT_TRUE(observe(ms));
        }
        fill_accuracy_debug(msg, manager.current(100'000'000));
        EXPECT_DOUBLE_EQ(msg.accuracy, 0.0);
        EXPECT_EQ(manager.feed_rate_hz(100'000'000), 0U);

        ASSERT_TRUE(manager.expire(AccuracyManager::Time {} + 250ms, 250'000'000));
        fill_accuracy_debug(msg, manager.current(100'000'000));
        EXPECT_TRUE(std::isnan(msg.accuracy));
        EXPECT_EQ(manager.feed_rate_hz(100'000'000), 0U);
        EXPECT_TRUE(std::isnan(msg.yaw_mm));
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

    TEST_F(AccuracyTest, counts_sixteen_of_twenty_in_open_left_window) {
        ASSERT_TRUE(observe(100));
        for (int i = 1; i <= 20; ++i) {
            sample.pitch.err = i % 5 == 0 ? 0.01 : 0.0;
            const auto result = observe(100 + 5 * i);
            ASSERT_TRUE(result);
            EXPECT_EQ(result->ready, i == 20);
            if (i == 20) {
                EXPECT_EQ(result->count, 20U);
                EXPECT_EQ(result->passed, 16U);
                EXPECT_DOUBLE_EQ(result->ratio, 0.8);
                rm_interfaces::msg::SolverDebug msg;
                fill_accuracy_debug(msg, result);
                EXPECT_DOUBLE_EQ(msg.accuracy, 80.0);
                EXPECT_EQ(manager.feed_rate_hz(100'000'000), 16U);
                EXPECT_NEAR(result->span_ms, 95.0, 1e-9);
            }
        }
    }

    TEST_F(AccuracyTest, ignores_duplicate_out_of_order_and_invalid_samples) {
        ASSERT_TRUE(observe(100));
        EXPECT_FALSE(observe(100));
        EXPECT_FALSE(observe(99));
        const auto next = observe(105);
        ASSERT_TRUE(next);
        EXPECT_EQ(next->count, 2U);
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
        EXPECT_EQ(switched->count, 1U);
        EXPECT_DOUBLE_EQ(switched->ratio, 0.0);
        sample.id = "4";
        const auto new_target = observe(110);
        ASSERT_TRUE(new_target);
        EXPECT_EQ(new_target->count, 1U);
        sample.header.frame_id = "map";
        const auto new_frame = observe(115);
        ASSERT_TRUE(new_frame);
        EXPECT_EQ(new_frame->count, 1U);
    }

    TEST_F(AccuracyTest, resets_only_when_configuration_changes) {
        sample.yaw.err = 0.008;
        ASSERT_TRUE(observe(100));
        manager.configure(config);
        const auto unchanged = observe(105);
        ASSERT_TRUE(unchanged);
        EXPECT_EQ(unchanged->count, 2U);
        config.horizontal_tolerance_mm = 20.0;
        manager.configure(config);
        const auto updated = observe(110);
        ASSERT_TRUE(updated);
        EXPECT_EQ(updated->count, 1U);
        EXPECT_FALSE(updated->yaw_ok && updated->pitch_ok);
        manager.reset();
        const auto restarted = observe(100);
        ASSERT_TRUE(restarted);
        EXPECT_EQ(restarted->count, 1U);
        EXPECT_FALSE(restarted->yaw_ok && restarted->pitch_ok);
    }

    TEST_F(AccuracyTest, maps_only_ready_current_windows_to_integer_rates) {
        constexpr int64_t START_NS = 100'000'000;
        EXPECT_EQ(manager.feed_rate_hz(START_NS), 0U);
        for (int ms = 100; ms < 200; ms += 5) {
            ASSERT_TRUE(observe(ms));
            EXPECT_EQ(manager.feed_rate_hz(START_NS), 0U);
        }
        ASSERT_TRUE(observe(200));
        EXPECT_EQ(manager.feed_rate_hz(START_NS), 20U);
        EXPECT_EQ(manager.feed_rate_hz(0), 0U);
        EXPECT_EQ(manager.feed_rate_hz(204'000'000), 0U);

        sample.pitch.err = 0.01;
        for (int ms = 205; ms <= 300; ms += 5) {
            ASSERT_TRUE(observe(ms));
            if (ms == 250) {
                EXPECT_EQ(manager.feed_rate_hz(START_NS), 10U);
            }
        }
        EXPECT_EQ(manager.feed_rate_hz(START_NS), 0U);
    }

    TEST_F(AccuracyTest, drops_rate_when_sample_age_expires_before_receive_timeout) {
        for (int ms = 100; ms <= 200; ms += 10) {
            ASSERT_TRUE(observe(ms));
        }
        EXPECT_EQ(manager.feed_rate_hz(100'000'000), 20U);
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
        EXPECT_EQ(fresh->count, 1U);
        EXPECT_FALSE(fresh->ready);
    }
} // namespace
} // namespace qd::auto_aim

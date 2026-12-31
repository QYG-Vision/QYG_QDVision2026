#include "armor_solver/heat_manager.hpp"

#include <gtest/gtest.h>

#include <cmath>
#include <limits>

namespace qd::auto_aim {
namespace {
    using namespace std::chrono_literals;
    const HeatManager::Time START {};

    class HeatTest: public ::testing::Test {
    protected:
        HeatManager monitor;
        HeatConfig config;
        HeatFeedback feedback { 230, 260, 0, true, true };

        /**
         * @brief 检查查询时刻的状态与许可。
         * @param now 本机单调时刻。
         * @param status 预期热量状态。
         * @param allowed 预期是否放行。
         */
        void check(HeatManager::Time now, HeatStatus status, bool allowed) const {
            const auto state = monitor.snapshot(now, config);
            EXPECT_EQ(state.status, status);
            EXPECT_EQ(heat_allows_fire(state.status), allowed);
        }
    };

    TEST_F(HeatTest, requires_feedback_and_explicit_offline_flag) {
        check(START, HeatStatus::UNINITIALIZED, false);
        const auto state = monitor.snapshot(START, config);
        EXPECT_TRUE(std::isnan(state.heat));
        EXPECT_TRUE(std::isnan(state.limit));
        EXPECT_TRUE(std::isnan(state.boundary));
        EXPECT_TRUE(std::isnan(state.age_ms));
        monitor.observe({}, START);
        check(START, HeatStatus::INVALID, false);
    }

    TEST_F(HeatTest, includes_next_shot_and_reserve_at_exact_boundary) {
        monitor.observe(feedback, START);
        check(START, HeatStatus::NORMAL, true);
        const auto state = monitor.snapshot(START, config);
        EXPECT_DOUBLE_EQ(state.heat, 230.0);
        EXPECT_DOUBLE_EQ(state.limit, 260.0);
        EXPECT_DOUBLE_EQ(state.boundary, 230.0);
        EXPECT_DOUBLE_EQ(state.age_ms, 0.0);

        feedback.heat = 231;
        monitor.observe(feedback, START + 1ms);
        check(START + 1ms, HeatStatus::LIMIT, false);
        feedback.heat = feedback.limit;
        monitor.observe(feedback, START + 2ms);
        check(START + 2ms, HeatStatus::LIMIT, false);
        feedback.heat++;
        monitor.observe(feedback, START + 3ms);
        check(START + 3ms, HeatStatus::OVERHEAT, false);
        EXPECT_DOUBLE_EQ(monitor.snapshot(START + 3ms, config).heat, 261.0);
    }

    TEST_F(HeatTest, reevaluates_reserve_without_another_packet) {
        monitor.observe(feedback, START);
        config.reserve_heat = 20.1;
        EXPECT_DOUBLE_EQ(monitor.snapshot(START, config).boundary, 229.9);
        check(START, HeatStatus::LIMIT, false);
        config.reserve_heat = 19.9;
        check(START, HeatStatus::NORMAL, true);
        config.reserve_heat = 0.0;
        monitor.observe({ 0, 10, 0, true, true }, START + 1ms);
        check(START + 1ms, HeatStatus::NORMAL, true);
        monitor.observe({ 0, 9, 0, true, true }, START + 2ms);
        EXPECT_DOUBLE_EQ(monitor.snapshot(START + 2ms, config).boundary, -1.0);
        check(START + 2ms, HeatStatus::LIMIT, false);
    }

    TEST_F(HeatTest, does_not_wrap_at_uint16_limit) {
        monitor.observe({ 65505, UINT16_MAX, 0, true, true }, START);
        check(START, HeatStatus::NORMAL, true);
        monitor.observe({ 65506, UINT16_MAX, 0, true, true }, START + 1ms);
        check(START + 1ms, HeatStatus::LIMIT, false);
    }

    TEST_F(HeatTest, invalid_online_data_replaces_previous_permission) {
        monitor.observe(feedback, START);
        check(START, HeatStatus::NORMAL, true);
        monitor.observe({ 0, 260, 0, false, true }, START + 1ms);
        check(START + 1ms, HeatStatus::INVALID, false);
        monitor.observe({ 0, 0, 0, true, true }, START + 2ms);
        check(START + 2ms, HeatStatus::INVALID, false);
        monitor.observe({ 0, 260, UINT16_MAX, true, true }, START + 3ms);
        check(START + 3ms, HeatStatus::INVALID, false);
        const auto state = monitor.snapshot(START + 4ms, config);
        EXPECT_TRUE(std::isnan(state.age_ms));
        EXPECT_TRUE(std::isnan(state.heat));
        EXPECT_TRUE(std::isnan(state.limit));
        EXPECT_TRUE(std::isnan(state.boundary));
    }

    TEST_F(HeatTest, total_age_includes_local_time_since_last_forwarding) {
        monitor.observe(feedback, START);
        feedback.age_ms = 90;
        monitor.observe(feedback, START + 90ms);
        check(START + 299500us, HeatStatus::NORMAL, true);
        EXPECT_DOUBLE_EQ(monitor.snapshot(START + 299500us, config).age_ms, 299.5);
        check(START + 300ms, HeatStatus::STALE, false);
        config.feedback_timeout_ms = 301.0;
        check(START + 300ms, HeatStatus::NORMAL, true);
        feedback.age_ms = 0;
        monitor.observe(feedback, START + 302ms);
        check(START + 302ms, HeatStatus::NORMAL, true);
    }

    TEST_F(HeatTest, expired_online_age_takes_precedence_over_cleared_valid_flag) {
        monitor.observe({ 0, 0, 299, false, true }, START);
        check(START, HeatStatus::INVALID, false);
        check(START + 1ms, HeatStatus::STALE, false);
        monitor.observe({ 0, 260, 300, true, true }, START + 2ms);
        check(START + 2ms, HeatStatus::STALE, false);
    }

    TEST_F(HeatTest, offline_requires_fresh_serial_reports_and_ends_on_reconnection) {
        const HeatFeedback offline { 0, 0, UINT16_MAX, false, false };
        monitor.observe(offline, START);
        EXPECT_TRUE(std::isnan(monitor.snapshot(START, config).boundary));
        check(START, HeatStatus::OFFLINE, true);
        monitor.observe(offline, START + 200ms);
        check(START + 499ms, HeatStatus::OFFLINE, true);
        check(START + 500ms, HeatStatus::STALE, false);
        monitor.observe({ 0, 0, 400, false, false }, START + 501ms);
        check(START + 501ms, HeatStatus::OFFLINE, true);
        monitor.observe({ 0, 0, UINT16_MAX, false, true }, START + 502ms);
        check(START + 502ms, HeatStatus::INVALID, false);
        monitor.observe(feedback, START + 503ms);
        check(START + 503ms, HeatStatus::NORMAL, true);
        check(START + 803ms, HeatStatus::STALE, false);
    }

    TEST_F(HeatTest, rejects_backward_times_until_an_ordered_report_arrives) {
        monitor.observe(feedback, START + 10ms);
        check(START + 9ms, HeatStatus::INVALID, false);
        check(START + 10ms, HeatStatus::NORMAL, true);
        monitor.observe({ 0, 0, UINT16_MAX, false, false }, START + 5ms);
        check(START + 11ms, HeatStatus::INVALID, false);
        monitor.observe(feedback, START + 8ms);
        check(START + 12ms, HeatStatus::INVALID, false);
        monitor.observe(feedback, START + 13ms);
        check(START + 13ms, HeatStatus::NORMAL, true);
    }

    TEST_F(HeatTest, rejects_invalid_configuration) {
        monitor.observe(feedback, START);
        config.feedback_timeout_ms = 0.0;
        check(START, HeatStatus::INVALID, false);
        for (const double value: { -1.0, std::numeric_limits<double>::infinity(),
                                   std::numeric_limits<double>::quiet_NaN() })
        {
            config = HeatConfig {};
            config.reserve_heat = value;
            check(START, HeatStatus::INVALID, false);
            config = HeatConfig {};
            config.feedback_timeout_ms = value;
            check(START, HeatStatus::INVALID, false);
        }
    }
} // namespace
} // namespace qd::auto_aim

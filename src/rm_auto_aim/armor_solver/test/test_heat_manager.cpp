#include "armor_solver/heat_manager.hpp"

#include <gtest/gtest.h>

#include <cmath>

namespace qd::auto_aim {
namespace {
    using namespace std::chrono_literals;
    const HeatManager::Time START {};
    class HeatTest: public ::testing::Test {
    protected:
        HeatManager monitor;
        HeatConfig config;
        HeatFeedback f { 130, 260, 30, 0, true, true };

        /** @brief 传入本次反馈。@return 同一时刻的热量状态。 */
        HeatState observe(HeatManager::Time now = START) {
            monitor.observe(f, now, config);
            return monitor.snapshot(now, config);
        }
    };

    TEST_F(HeatTest, NoFeedback) {
        EXPECT_EQ(monitor.snapshot(START, config).status, HeatStatus::UNINITIALIZED);
    }

    TEST_F(HeatTest, ZeroHeat) {
        f.heat = 0;
        EXPECT_DOUBLE_EQ(observe().ratio, 0);
    }

    TEST_F(HeatTest, Half) {
        EXPECT_DOUBLE_EQ(observe().ratio, 0.5);
    }

    TEST_F(HeatTest, AtLimit) {
        f.heat = 260;
        EXPECT_DOUBLE_EQ(observe().ratio, 1);
        EXPECT_EQ(observe().status, HeatStatus::WARNING);
    }

    TEST_F(HeatTest, BeyondLimit) {
        f.heat = 270;
        const auto s = observe();
        EXPECT_EQ(s.status, HeatStatus::OVERHEAT);
        EXPECT_GT(s.ratio, 1);
        EXPECT_EQ(s.remaining, -10);
    }

    TEST_F(HeatTest, ZeroLimit) {
        f.limit = 0;
        EXPECT_FALSE(observe().valid);
    }

    TEST_F(HeatTest, Offline) {
        f.online = false;
        EXPECT_EQ(observe().status, HeatStatus::OFFLINE);
    }

    TEST_F(HeatTest, offline_keeps_the_requested_rate_and_upstream_permission) {
        config.control_feed_rate = true;
        f.online = false;
        f.valid = false;
        f.age_ms = UINT16_MAX;
        const auto offline = observe();
        EXPECT_EQ(offline.status, HeatStatus::OFFLINE);
        EXPECT_FALSE(offline.valid);
        EXPECT_EQ(offline.speed_limit_hz, 20U);
        const auto result = monitor.apply(true, 16, START, config);
        EXPECT_TRUE(result.fire_advice);
        EXPECT_EQ(result.feed_rate_hz, 16U);
        const auto denied = monitor.apply(false, 16, START, config);
        EXPECT_FALSE(denied.fire_advice);
        EXPECT_EQ(denied.feed_rate_hz, 16U);
        const auto no_reference = monitor.apply(false, 0, START, config);
        EXPECT_FALSE(no_reference.fire_advice);
        EXPECT_EQ(no_reference.feed_rate_hz, 0U);
    }

    TEST_F(HeatTest, distinguishes_expired_feedback_from_invalid_and_offline) {
        f.valid = false;
        f.age_ms = 299;
        EXPECT_EQ(observe().status, HeatStatus::INVALID);
        EXPECT_EQ(monitor.snapshot(START + 1ms, config).status, HeatStatus::STALE);
        f.online = false;
        f.age_ms = 300;
        EXPECT_EQ(observe(START + 1ms).status, HeatStatus::OFFLINE);
    }

    TEST_F(HeatTest, monitoring_only_preserves_upstream_command) {
        config.control_feed_rate = false;
        f.heat = 270;
        observe();
        HeatState decision;
        const auto result = monitor.apply(true, 15, START, config, &decision);
        EXPECT_EQ(decision.status, HeatStatus::OVERHEAT);
        EXPECT_EQ(decision.speed_limit_hz, 0U);
        EXPECT_TRUE(result.fire_advice);
        EXPECT_EQ(result.feed_rate_hz, 15U);
        EXPECT_FALSE(monitor.snapshot(START, config).violation);
    }

    TEST_F(HeatTest, zero_rate_keeps_permission_unless_heat_blocks_it) {
        config.control_feed_rate = true;
        f.heat = 0;
        observe();
        const auto allowed = monitor.apply(true, 0, START, config);
        EXPECT_TRUE(allowed.fire_advice);
        EXPECT_EQ(allowed.feed_rate_hz, 0U);
        EXPECT_FALSE(monitor.snapshot(START, config).violation);

        f.heat = f.limit;
        observe(START + 1ms);
        const auto stopped = monitor.apply(true, 0, START + 1ms, config);
        EXPECT_FALSE(stopped.fire_advice);
        EXPECT_EQ(stopped.feed_rate_hz, 0U);
    }

    TEST_F(HeatTest, blocks_missing_invalid_and_stale_feedback_then_recovers) {
        config.control_feed_rate = true;
        EXPECT_FALSE(monitor.apply(true, 16, START, config).fire_advice);
        f.valid = false;
        observe();
        EXPECT_FALSE(monitor.apply(true, 16, START, config).fire_advice);
        f.valid = true;
        f.age_ms = 90;
        observe();
        EXPECT_TRUE(monitor.apply(true, 16, START + 209ms, config).fire_advice);
        const auto stopped = monitor.apply(true, 16, START + 210ms, config);
        EXPECT_FALSE(stopped.fire_advice);
        EXPECT_EQ(stopped.feed_rate_hz, 0U);
        f.age_ms = 0;
        observe(START + 211ms);
        const auto fresh = monitor.apply(true, 16, START + 211ms, config);
        EXPECT_TRUE(fresh.fire_advice);
        EXPECT_EQ(fresh.feed_rate_hz, 16U);
    }

    TEST_F(HeatTest, only_fresh_offline_reports_bypass_heat_control) {
        config.control_feed_rate = true;
        f.heat = f.limit;
        observe();
        EXPECT_FALSE(monitor.apply(true, 12, START, config).fire_advice);
        f.online = false;
        f.age_ms = UINT16_MAX;
        observe(START + 1ms);
        EXPECT_TRUE(monitor.apply(true, 12, START + 300ms, config).fire_advice);
        EXPECT_EQ(monitor.snapshot(START + 301ms, config).status, HeatStatus::STALE);
        EXPECT_FALSE(monitor.apply(true, 12, START + 301ms, config).fire_advice);
        f.online = true;
        EXPECT_EQ(observe(START + 302ms).status, HeatStatus::INVALID);
        EXPECT_FALSE(monitor.apply(true, 12, START + 302ms, config).fire_advice);
    }

    TEST_F(HeatTest, normal_checks_whole_shots_and_warning_caps_by_cooling) {
        config.control_feed_rate = true;
        f.heat = 220;
        const auto normal = observe();
        EXPECT_EQ(normal.status, HeatStatus::NORMAL);
        EXPECT_EQ(normal.speed_limit_hz, 10U);
        EXPECT_EQ(monitor.apply(true, 16, START, config).feed_rate_hz, 10U);
        f.heat = 221;
        const auto warning = observe(START + 100ms);
        EXPECT_EQ(warning.status, HeatStatus::WARNING);
        EXPECT_EQ(warning.speed_limit_hz, 3U);
        HeatState decision;
        const auto reduced = monitor.apply(true, 16, START + 100ms, config, &decision);
        EXPECT_EQ(decision.status, HeatStatus::WARNING);
        EXPECT_EQ(decision.speed_limit_hz, reduced.feed_rate_hz);
        EXPECT_TRUE(reduced.fire_advice);
        EXPECT_EQ(reduced.feed_rate_hz, 3U);
        const auto stats = monitor.snapshot(START + 100ms, config);
        EXPECT_EQ(stats.input, 16);
        EXPECT_EQ(stats.output, 3);
        EXPECT_FALSE(stats.violation);
        EXPECT_EQ(monitor.apply(true, 2, START + 101ms, config).feed_rate_hz, 2U);
        EXPECT_FALSE(monitor.apply(false, 16, START + 102ms, config).fire_advice);
        const auto denied = monitor.snapshot(START + 102ms, config);
        EXPECT_EQ(denied.requested_speed_hz, 16U);
        EXPECT_EQ(denied.input, 0);
        EXPECT_EQ(denied.output, 0);
    }

    TEST_F(HeatTest, stops_at_reserve_limit_and_overheat) {
        config.control_feed_rate = true;
        f.heat = 240;
        observe();
        EXPECT_TRUE(monitor.apply(true, 20, START, config).fire_advice);
        for (const auto heat: { 241, 260, 261 }) {
            f.heat = heat;
            EXPECT_EQ(observe().speed_limit_hz, 0U);
            const auto result = monitor.apply(true, 20, START, config);
            EXPECT_FALSE(result.fire_advice);
            EXPECT_EQ(result.feed_rate_hz, 0U);
            EXPECT_EQ(monitor.snapshot(START, config).output, 0);
        }
        f.heat = 221;
        f.cooling = 0;
        observe();
        EXPECT_FALSE(monitor.apply(true, 20, START, config).fire_advice);
    }

    TEST_F(HeatTest, InvalidFeedback) {
        f.valid = false;
        EXPECT_EQ(observe().status, HeatStatus::INVALID);
    }

    TEST_F(HeatTest, UnknownAge) {
        f.age_ms = UINT16_MAX;
        EXPECT_FALSE(observe().valid);
    }

    TEST_F(HeatTest, TimeoutIncludesLocalElapsedTime) {
        f.age_ms = 90;
        observe();
        EXPECT_TRUE(monitor.snapshot(START + 209ms, config).valid);
        EXPECT_EQ(monitor.snapshot(START + 210ms, config).status, HeatStatus::STALE);
        config.feedback_timeout_ms = 310;
        EXPECT_TRUE(monitor.snapshot(START + 210ms, config).valid);
    }

    TEST_F(HeatTest, CoolingTick) {
        EXPECT_EQ(HeatManager::advance(100, 0, 1, 30), 97);
        EXPECT_EQ(HeatManager::advance(100, 1, 0, 30), 110);
    }

    TEST_F(HeatTest, TenTicks) {
        EXPECT_EQ(HeatManager::advance(100, 0, 10, 30), 70);
    }

    TEST_F(HeatTest, CoolingFloor) {
        EXPECT_EQ(HeatManager::advance(2, 0, 1, 30), 0);
    }

    TEST_F(HeatTest, RefereeReset) {
        observe();
        f.heat = 0;
        EXPECT_EQ(observe(START + 100ms).heat, 0);
    }

    TEST_F(HeatTest, SameValueNewAge) {
        observe();
        f.age_ms = 90;
        observe(START + 90ms);
        f.age_ms = 0;
        EXPECT_EQ(observe(START + 100ms).interval_ms, 100);
    }

    TEST_F(HeatTest, SameAgeAtRefereeRate) {
        observe();
        EXPECT_EQ(observe(START + 100ms).interval_ms, 100);
    }

    TEST_F(HeatTest, RepeatedForwarding) {
        observe();
        f.age_ms = 95;
        EXPECT_TRUE(std::isnan(observe(START + 95ms).interval_ms));
        EXPECT_FALSE(monitor.snapshot(START + 300ms, config).valid);
    }

    TEST_F(HeatTest, PermissionViolation) {
        monitor.record(false, 1, true, 1, START);
        EXPECT_TRUE(monitor.snapshot(START, config).violation);
        monitor.record(false, 1, false, 1, START);
        EXPECT_EQ(monitor.snapshot(START, config).output, 0);
    }

    TEST_F(HeatTest, RateViolation) {
        monitor.record(true, 10, true, 16, START);
        EXPECT_TRUE(monitor.snapshot(START, config).violation);
    }

    TEST_F(HeatTest, SlidingVariation) {
        monitor.record(true, 20, true, 20, START);
        monitor.record(true, 10, true, 10, START + 100ms);
        monitor.record(true, 18, true, 18, START + 200ms);
        const auto s = monitor.snapshot(START + 200ms, config);
        EXPECT_EQ(s.total_variation, 18);
        EXPECT_EQ(s.second_difference, 18);
        config.statistics_window_s = 0.15;
        EXPECT_EQ(monitor.snapshot(START + 250ms, config).total_variation, 8);
        EXPECT_EQ(monitor.snapshot(START + 350ms, config).total_variation, 0);
    }

    TEST_F(HeatTest, InvalidBreaksBaseline) {
        observe();
        f.valid = false;
        EXPECT_TRUE(std::isnan(observe(START + 50ms).heat));
        f.valid = true;
        EXPECT_TRUE(std::isnan(observe(START + 100ms).error));
    }

    TEST_F(HeatTest, ClearHistory) {
        monitor.record(true, 20, true, 20, START);
        monitor.reset_commands();
        EXPECT_FALSE(monitor.snapshot(START, config).command_present);
    }

    TEST_F(HeatTest, independent_rate_window_and_timeout) {
        f.heat = 220;
        EXPECT_EQ(observe().speed_limit_hz, 10U);
        config.feedback_timeout_ms = 200;
        EXPECT_EQ(monitor.snapshot(START + 199ms, config).speed_limit_hz, 10U);
        config.rate_limit_window_ms = 500;
        EXPECT_EQ(monitor.snapshot(START + 199ms, config).speed_limit_hz, 6U);
        EXPECT_EQ(monitor.snapshot(START + 200ms, config).status, HeatStatus::STALE);
        config.rate_limit_window_ms = 0;
        EXPECT_EQ(observe(START + 201ms).speed_limit_hz, 0U);
    }

    TEST_F(HeatTest, warning_tracks_feedback_between_commands) {
        config.control_feed_rate = true;
        f.heat = 220;
        EXPECT_EQ(observe().status, HeatStatus::NORMAL);
        f.heat = 221;
        monitor.observe(f, START + 10ms, config);
        f.heat = 220;
        EXPECT_EQ(observe(START + 20ms).status, HeatStatus::WARNING);
        EXPECT_EQ(monitor.apply(true, 20, START + 20ms, config).feed_rate_hz, 3U);
        f.heat = 209;
        EXPECT_EQ(observe(START + 30ms).speed_limit_hz, 3U);
        f.heat = 208;
        EXPECT_EQ(observe(START + 40ms).status, HeatStatus::NORMAL);
        EXPECT_EQ(monitor.apply(true, 20, START + 40ms, config).feed_rate_hz, 13U);
        f.heat = 220;
        EXPECT_EQ(observe(START + 50ms).speed_limit_hz, 10U);
    }

    TEST_F(HeatTest, stale_samples_do_not_clear_warning) {
        f.heat = 261;
        EXPECT_EQ(observe().status, HeatStatus::OVERHEAT);
        f.heat = 0;
        f.age_ms = 300;
        EXPECT_EQ(observe(START + 300ms).speed_limit_hz, 0U);
        f.age_ms = 0;
        f.heat = 220;
        EXPECT_EQ(observe(START + 310ms).status, HeatStatus::WARNING);
        config.warning_exit_ratio = 0.85;
        EXPECT_EQ(monitor.snapshot(START + 310ms, config).status, HeatStatus::NORMAL);
    }

    TEST_F(HeatTest, LiveThresholds) {
        observe();
        f.heat = 137;
        const auto s = observe(START + 100ms);
        EXPECT_EQ(s.estimated, 127);
        EXPECT_EQ(s.error, 10);
        EXPECT_TRUE(s.model_warning);
        config.model_error_threshold = 11;
        config.warning_exit_ratio = 0.45;
        config.warning_enter_ratio = 0.5;
        const auto updated = monitor.snapshot(START + 100ms, config);
        EXPECT_FALSE(updated.model_warning);
        EXPECT_EQ(updated.status, HeatStatus::WARNING);
    }
} // namespace
} // namespace qd::auto_aim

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

        /** @brief 传入本次反馈。@return 同一时刻的旁路状态。 */
        HeatState observe(HeatManager::Time now = START) {
            monitor.observe(f, now);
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

    TEST_F(HeatTest, LiveThresholds) {
        observe();
        f.heat = 137;
        const auto s = observe(START + 100ms);
        EXPECT_EQ(s.estimated, 127);
        EXPECT_EQ(s.error, 10);
        EXPECT_TRUE(s.model_warning);
        config.model_error_threshold = 11;
        config.warning_ratio = 0.5;
        const auto updated = monitor.snapshot(START + 100ms, config);
        EXPECT_FALSE(updated.model_warning);
        EXPECT_EQ(updated.status, HeatStatus::WARNING);
    }
} // namespace
} // namespace qd::auto_aim

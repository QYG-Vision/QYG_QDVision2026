#include "armor_solver/fire_tolerance.hpp"

#include <cmath>
#include <gtest/gtest.h>
#include <limits>

namespace qd::auto_aim {
namespace {
    constexpr double DEG = M_PI / 180.0;
    constexpr double NAN_VALUE = std::numeric_limits<double>::quiet_NaN();

    FireTolerance geometry(double d, double angle, const FireToleranceConfig& config = {}) {
        return calculate_fire_tolerance(
            { d, 0.0, 0.0, angle * DEG, 0.0 }, plate_size("3", 4), config,
            [d](double z) { return std::atan2(z, d); }
        );
    }

    TEST(FireTolerance, uses_active_plate_dimensions_in_metres) {
        EXPECT_DOUBLE_EQ(plate_size("sentry", 4).height, 0.125);
        EXPECT_DOUBLE_EQ(plate_size("1", 4).width, 0.230);
        EXPECT_DOUBLE_EQ(plate_size("4", 2).width, 0.230);
        EXPECT_DOUBLE_EQ(plate_size("4", 4).width, 0.135);
        EXPECT_DOUBLE_EQ(plate_size("base", 4).height, 0.100);
        EXPECT_DOUBLE_EQ(plate_size("outpost", 3).height, 0.100);
        EXPECT_DOUBLE_EQ(plate_size("negative", 4).width, 0.0);
    }

    TEST(FireTolerance, actual_edge_angles_match_four_metre_example) {
        const auto front = geometry(4.0, 0);
        const auto tilted = geometry(4.0, 45);
        ASSERT_TRUE(front.valid());
        EXPECT_NEAR(front.yaw / DEG, 0.466856, 1e-6);
        EXPECT_NEAR(tilted.yaw / DEG, 0.183090, 1e-6);
        EXPECT_DOUBLE_EQ(tilted.pitch, front.pitch);
        EXPECT_NEAR(geometry(4.0, -45).yaw, tilted.yaw, 1e-12);
        EXPECT_GT(geometry(2.0, 0).yaw, front.yaw);
    }

    TEST(FireTolerance, wraps_edges_and_retains_the_narrower_side) {
        const auto reversed = calculate_fire_tolerance(
            { -4.0, 0.0, 0.0, M_PI + M_PI / 4.0, 0.0 }, plate_size("3", 4), {},
            [](double z) { return z > 0.0 ? 0.01 : -0.02; }
        );
        EXPECT_NEAR(reversed.yaw, geometry(4.0, 45).yaw, 1e-12);
        EXPECT_DOUBLE_EQ(reversed.pitch, 0.01);
    }

    TEST(FireTolerance, floor_applies_per_axis_until_either_dispersion_exceeds_half_size) {
        const auto narrow = geometry(5.0, 45);
        EXPECT_DOUBLE_EQ(narrow.yaw, 0.1 * DEG);
        EXPECT_GT(narrow.pitch, 0.1 * DEG);
        const auto wide = geometry(4.0, 60);
        EXPECT_DOUBLE_EQ(wide.yaw, 0.1 * DEG);
        EXPECT_DOUBLE_EQ(wide.pitch, 0.1 * DEG);
        const FireToleranceConfig config { 0.1, 1.0, 0.15, 0.08 };
        const auto vertical = geometry(4.0, 0, config);
        EXPECT_DOUBLE_EQ(vertical.yaw, 0.15 * DEG);
        EXPECT_DOUBLE_EQ(vertical.pitch, 0.08 * DEG);
    }

    TEST(FireTolerance, floor_never_recovers_invalid_geometry_or_missing_trajectory) {
        EXPECT_FALSE(geometry(4.0, 180).valid());
        EXPECT_FALSE(geometry(4.0, 90).valid());
        EXPECT_FALSE(geometry(0.0, 0).valid());
        EXPECT_FALSE(geometry(NAN_VALUE, 0).valid());
        EXPECT_FALSE(geometry(4.0, 0, { -0.2, 0.1, 0.1, 0.1 }).valid());
        EXPECT_FALSE(calculate_fire_tolerance(
            { 3.0, 0.0, 0.0, 0, 0 }, plate_size("3", 4), {},
            [](double) -> std::optional<double> { return std::nullopt; }
        ).valid());
    }

    struct FireDecisionTest : ::testing::Test {
        FireSample sample { geometry(4, 0), -0.25 * DEG, 0.1 * DEG, 4.0, 3.0 };

        FireDecision check(HeatStatus heat = HeatStatus::NORMAL, int low = 1, int high = 20) {
            return evaluate_fire(nullptr, sample, 20.0, heat, low, high);
        }
    };

    TEST_F(FireDecisionTest, rejects_first_overshoot_and_recovers_on_first_good_sample) {
        EXPECT_EQ(check().reason, nullptr);
        sample.yaw_error = -0.8 * DEG;
        EXPECT_STREQ(check().reason, "yaw_error");
        EXPECT_EQ(check().feed_hz, 0);
        sample.yaw_error = -0.25 * DEG;
        EXPECT_TRUE(check().tolerance_fire);
        sample.tolerance = geometry(4, 45);
        EXPECT_STREQ(check().reason, "yaw_error");
        EXPECT_GT(check().ratio, 1.0);
    }

    TEST_F(FireDecisionTest, both_axes_must_be_strictly_inside) {
        sample.yaw_error = 0.9 * sample.tolerance.yaw;
        sample.pitch_error = -0.9 * sample.tolerance.pitch;
        EXPECT_NEAR(check().ratio, 0.9, 1e-12);
        EXPECT_TRUE(check().tolerance_fire);
        sample.pitch_error = -sample.tolerance.pitch;
        EXPECT_STREQ(check().reason, "pitch_error");
        sample.pitch_error = NAN_VALUE;
        EXPECT_STREQ(check().reason, "invalid_tolerance");
        sample.pitch_error = 0.0;
        sample.tolerance = {};
        EXPECT_FALSE(check().tolerance_fire);
    }

    TEST_F(FireDecisionTest, no_reuse_when_missing_or_old_by_either_clock) {
        EXPECT_STREQ(evaluate_fire(nullptr, {}, 20.0, HeatStatus::NORMAL, 1, 20).reason,
                     "waiting_feedback");
        EXPECT_STREQ(evaluate_fire("plate_mismatch", sample, 20.0, HeatStatus::NORMAL, 1, 20).reason,
                     "plate_mismatch");
        for (double stale: { 20.0, 21.0, -1.0, NAN_VALUE }) {
            sample.age_ms = stale;
            sample.received_ms = 1.0;
            EXPECT_STREQ(check().reason, "feedback_timeout");
            sample.age_ms = 1.0;
            sample.received_ms = stale;
            EXPECT_STREQ(check().reason, "feedback_timeout");
        }
    }

    TEST_F(FireDecisionTest, retains_heat_protection_and_reports_why) {
        EXPECT_STREQ(check(HeatStatus::UNINITIALIZED).reason, "heat_wait");
        EXPECT_STREQ(check(HeatStatus::LIMIT).reason, "heat_limit");
        EXPECT_STREQ(check(HeatStatus::OVERHEAT).reason, "overheat");
        EXPECT_STREQ(check(HeatStatus::STALE).reason, "heat_stale");
        EXPECT_STREQ(check(HeatStatus::INVALID).reason, "heat_invalid");
        EXPECT_TRUE(check(HeatStatus::LIMIT).tolerance_fire);
        EXPECT_EQ(check(HeatStatus::LIMIT).feed_hz, 0);
        EXPECT_EQ(check(HeatStatus::OFFLINE).reason, nullptr);
    }

    TEST_F(FireDecisionTest, observe_only_and_manual_limits) {
        const auto observe = check(HeatStatus::NORMAL, 0);
        EXPECT_TRUE(observe.tolerance_fire);
        EXPECT_EQ(observe.reason, nullptr);
        EXPECT_EQ(observe.feed_hz, 0);
        EXPECT_EQ(check(HeatStatus::NORMAL, 3, 15).feed_hz, 3);
        EXPECT_STREQ(check(HeatStatus::NORMAL, -1, 15).reason, "feed_invalid");
        EXPECT_STREQ(check(HeatStatus::NORMAL, 10, 9).reason, "feed_invalid");
        EXPECT_STREQ(check(HeatStatus::NORMAL, 1, 21).reason, "feed_invalid");
    }
} // namespace
} // namespace qd::auto_aim

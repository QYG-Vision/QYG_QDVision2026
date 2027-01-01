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

    TEST(FireTolerance, uses_remaining_angle_even_below_one_tenth_of_a_degree) {
        const auto narrow = geometry(5.0, 45);
        ASSERT_TRUE(narrow.valid());
        EXPECT_NEAR(narrow.yaw / DEG, 0.046904, 1e-6);
        EXPECT_GT(narrow.pitch, 0.1 * DEG);
        EXPECT_LT(geometry(6.0, 0).pitch, 0.1 * DEG);
        EXPECT_TRUE(geometry(6.0, 0).valid());
        EXPECT_FALSE(geometry(4.0, 60).valid());
        EXPECT_FALSE(geometry(4.0, 0, { 0.1, 1.0 }).valid());
    }

    TEST(FireTolerance, exact_tangency_on_either_axis_cannot_be_used) {
        const auto pitch_at = [](double z) { return std::atan2(z, 4.0); };
        const ImpactPlate plate { 4.0, 0.0, 0.0, 0.0, 0.0 };
        const double diameter = 2.0 * 4.0 * 0.5 * DEG;
        EXPECT_FALSE(calculate_fire_tolerance(plate, { diameter, 0.2 }, {}, pitch_at).valid());
        EXPECT_FALSE(calculate_fire_tolerance(plate, { 0.2, diameter }, {}, pitch_at).valid());
    }

    TEST(FireTolerance, rejects_invalid_geometry_or_missing_trajectory) {
        EXPECT_FALSE(geometry(4.0, 180).valid());
        EXPECT_FALSE(geometry(4.0, 90).valid());
        EXPECT_FALSE(geometry(0.0, 0).valid());
        EXPECT_FALSE(geometry(NAN_VALUE, 0).valid());
        EXPECT_FALSE(geometry(4.0, 0, { -0.2, 0.1 }).valid());
        EXPECT_FALSE(calculate_fire_tolerance(
            { 3.0, 0.0, 0.0, 0, 0 }, plate_size("3", 4), {},
            [](double) -> std::optional<double> { return std::nullopt; }
        ).valid());
    }

    struct FireDecisionTest : ::testing::Test {
        FireSample sample { geometry(4, 0), -0.25 * DEG, 0.1 * DEG, 4.0, 3.0 };

        FireDecision check(HeatStatus heat = HeatStatus::NORMAL, double facing_deg = 0.0,
                           const FeedRateConfig& config = {}) {
            return evaluate_fire(nullptr, sample, 20.0, heat, facing_deg * DEG, config);
        }
    };

    TEST(FeedRate, default_projection_is_symmetric_and_monotone) {
        const FeedRateConfig config;
        EXPECT_EQ(config.request_hz(0.0), 20);
        EXPECT_EQ(config.request_hz(20 * DEG), 20);
        EXPECT_EQ(config.request_hz(29 * DEG), 14);
        EXPECT_EQ(config.request_hz(35 * DEG), 10);
        EXPECT_EQ(config.request_hz(40 * DEG), 5);
        EXPECT_EQ(config.request_hz(45 * DEG), 0);
        EXPECT_EQ(config.request_hz(70 * DEG), 0);
        int previous = 20;
        for (int i = 0; i <= 900; ++i) {
            const double angle = i * 0.1 * DEG;
            const auto hz = config.request_hz(angle);
            ASSERT_TRUE(hz.has_value());
            EXPECT_EQ(hz, config.request_hz(-angle));
            EXPECT_LE(*hz, previous);
            previous = *hz;
        }
    }

    TEST(FeedRate, independently_adjusts_angle_and_frequency_bounds) {
        const FeedRateConfig config { 10.0, 60.0, 4, 16 };
        EXPECT_EQ(config.request_hz(-10 * DEG), 16);
        EXPECT_EQ(config.request_hz(60 * DEG), 4);
        EXPECT_EQ(config.request_hz(75 * DEG), 4);
        const double mid = std::acos((std::cos(10 * DEG) + std::cos(60 * DEG)) / 2.0);
        EXPECT_EQ(config.request_hz(mid), 10);
        const FeedRateConfig fixed { 20.0, 45.0, 8, 8 };
        EXPECT_EQ(fixed.request_hz(30 * DEG), 8);
    }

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
        EXPECT_STREQ(evaluate_fire(nullptr, {}, 20.0, HeatStatus::NORMAL, 0.0, {}).reason,
                     "waiting_feedback");
        EXPECT_STREQ(evaluate_fire("plate_mismatch", sample, 20.0, HeatStatus::NORMAL, 0.0, {}).reason,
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

    TEST_F(FireDecisionTest, permits_zero_and_recomputes_speed_from_future_pose) {
        const auto observe = check(HeatStatus::NORMAL, 0.0, { 20.0, 45.0, 0, 0 });
        EXPECT_TRUE(observe.tolerance_fire);
        EXPECT_EQ(observe.reason, nullptr);
        EXPECT_EQ(observe.feed_hz, 0);
        const auto side = check(HeatStatus::NORMAL, 45.0);
        EXPECT_EQ(side.reason, nullptr);
        EXPECT_EQ(side.feed_hz, 0);
        EXPECT_EQ(check().feed_hz, 20);
        EXPECT_EQ(check(HeatStatus::NORMAL, -29.0, { 20, 45, 4, 20 }).feed_hz, 16);
        sample.yaw_error = sample.tolerance.yaw * 0.95;
        EXPECT_EQ(check().feed_hz, 20);
        sample.yaw_error = sample.tolerance.yaw;
        EXPECT_EQ(check().feed_hz, 0);
    }

    TEST_F(FireDecisionTest, rejects_invalid_bounds_or_prediction_without_feeding) {
        for (const auto& config: {
                 FeedRateConfig { -1, 45, 1, 20 }, FeedRateConfig { 20, 20, 1, 20 },
                 FeedRateConfig { 50, 45, 1, 20 }, FeedRateConfig { 20, 91, 1, 20 },
                 FeedRateConfig { NAN_VALUE, 45, 1, 20 }, FeedRateConfig { 20, 45, -1, 10 },
                 FeedRateConfig { 20, 45, 1, 21 }, FeedRateConfig { 20, 45, 12, 11 } })
        {
            const auto result = check(HeatStatus::NORMAL, 0, config);
            EXPECT_STREQ(result.reason, "feed_invalid");
            EXPECT_EQ(result.feed_hz, 0);
        }
        const auto invalid = check(HeatStatus::NORMAL, NAN_VALUE);
        EXPECT_STREQ(invalid.reason, "invalid_facing");
        EXPECT_EQ(invalid.feed_hz, 0);
    }

    TEST_F(FireDecisionTest, zero_error_is_not_enough_without_remaining_area) {
        sample.yaw_error = sample.pitch_error = 0.0;
        sample.tolerance = geometry(7.7, 40, { 0.9, 0.9 });
        const auto result = check();
        EXPECT_STREQ(result.reason, "invalid_tolerance");
        EXPECT_FALSE(result.tolerance_fire);
        EXPECT_EQ(result.feed_hz, 0);
    }
} // namespace
} // namespace qd::auto_aim

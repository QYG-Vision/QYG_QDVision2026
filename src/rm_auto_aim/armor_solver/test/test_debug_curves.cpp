#include "armor_solver/debug_curves.hpp"

#include <cmath>
#include <gtest/gtest.h>

namespace qd::auto_aim {
namespace {
    TEST(DebugCurves, preserves_feedback_time_and_converts_all_axis_values_to_degrees) {
        TrackingMonitor::Result sample;
        sample.header.stamp.sec = 51;
        sample.header.stamp.nanosec = 300;
        sample.header.frame_id = "odom";
        sample.yaw.ref = M_PI / 2.0;
        sample.yaw.mpc_ref = M_PI / 4.0;
        sample.yaw.plan = M_PI / 3.0;
        sample.yaw.actual = M_PI / 4.0;
        sample.yaw.plan_err = M_PI / 6.0;
        sample.yaw.track_err = M_PI / 12.0;
        sample.yaw.err = M_PI / 4.0;
        sample.pitch.err = -M_PI / 4.0;
        sample.pitch.rmse = M_PI / 6.0;

        const auto msg = make_tracking_debug(sample);
        EXPECT_EQ(msg.header, sample.header);
        EXPECT_NEAR(msg.yaw.ref, 90.0, 1e-10);
        EXPECT_NEAR(msg.yaw.mpc_ref, 45.0, 1e-10);
        EXPECT_NEAR(msg.yaw.plan, 60.0, 1e-10);
        EXPECT_NEAR(msg.yaw.actual, 45.0, 1e-10);
        EXPECT_NEAR(msg.yaw.plan_err, 30.0, 1e-10);
        EXPECT_NEAR(msg.yaw.track_err, 15.0, 1e-10);
        EXPECT_NEAR(msg.yaw.err, 45.0, 1e-10);
        EXPECT_NEAR(msg.pitch.err, -45.0, 1e-10);
        EXPECT_NEAR(msg.pitch.rmse, 30.0, 1e-10);
        EXPECT_TRUE(std::isnan(msg.yaw.rmse));
    }

    TEST(FireBlockReason, checks_planning_before_rms_and_heat) {
        AccuracySample sample;
        sample.rms = 0.0;
        const auto check = [&](bool tracking, bool valid, bool planned, HeatStatus heat) {
            return fire_block_reason(tracking, valid, planned, &sample, 1.0, "waiting", heat);
        };
        EXPECT_STREQ(check(false, false, false, HeatStatus::INVALID), "no_target");
        EXPECT_STREQ(check(true, false, false, HeatStatus::INVALID), "plan_failed");
        EXPECT_STREQ(check(true, true, false, HeatStatus::INVALID), "mpc_hold");
        EXPECT_STREQ(check(true, true, true, HeatStatus::UNINITIALIZED), "heat_wait");
        EXPECT_STREQ(check(true, true, true, HeatStatus::LIMIT), "heat_limit");
        EXPECT_STREQ(check(true, true, true, HeatStatus::OVERHEAT), "overheat");
        EXPECT_STREQ(check(true, true, true, HeatStatus::STALE), "heat_stale");
        EXPECT_STREQ(check(true, true, true, HeatStatus::INVALID), "heat_invalid");
        EXPECT_EQ(check(true, true, true, HeatStatus::NORMAL), nullptr);
        EXPECT_EQ(check(true, true, true, HeatStatus::OFFLINE), nullptr);
        sample.rms = 0.1;
        EXPECT_STREQ(check(true, true, true, HeatStatus::STALE), "rms_error");
        EXPECT_STREQ(check(true, true, true, HeatStatus::OFFLINE), "rms_error");
    }
} // namespace
} // namespace qd::auto_aim

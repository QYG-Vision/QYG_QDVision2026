#include "armor_solver/debug_curves.hpp"

#include <cmath>
#include <gtest/gtest.h>
#include <limits>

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

    TEST(FireAdvice, checks_target_plan_and_feedback_before_rms) {
        AccuracySample sample {};
        sample.rms = 0.0;
        EXPECT_STREQ(fire_block_reason(false, false, false, nullptr, 0.0, "wait"), "no_target");
        EXPECT_STREQ(fire_block_reason(true, false, false, nullptr, 0.0, "wait"), "plan_failed");
        EXPECT_STREQ(fire_block_reason(true, true, false, &sample, 1.0, "wait"), "mpc_hold");
        EXPECT_STREQ(fire_block_reason(true, true, true, nullptr, 0.0, "timeout"), "timeout");
    }

    TEST(FireAdvice, includes_the_limit_and_rejects_invalid_rms_or_limit) {
        AccuracySample sample {};
        EXPECT_STREQ(fire_block_reason(true, true, true, &sample, 1.0, "wait"), "rms_error");
        sample.rms = M_PI / 180.0;
        EXPECT_EQ(fire_block_reason(true, true, true, &sample, 1.0, "wait"), nullptr);
        EXPECT_STREQ(fire_block_reason(true, true, true, &sample, 0.99, "wait"), "rms_error");
        for (double limit: { 0.0, -1.0, 181.0, std::numeric_limits<double>::quiet_NaN() }) {
            EXPECT_STREQ(
                fire_block_reason(true, true, true, &sample, limit, "wait"), "rms_limit_unset"
            );
        }
    }
} // namespace
} // namespace qd::auto_aim

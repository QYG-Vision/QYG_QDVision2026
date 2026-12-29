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

    TEST(DecisionReason, distinguishes_planner_hold_heat_stop_and_rate_limiting) {
        rm_interfaces::msg::SolverDebug msg;
        msg.tracking = true;
        msg.feed_req = 17;
        EXPECT_STREQ(decision_reason(msg, true, false, HeatStatus::STALE, "normal"), "mpc_hold");
        EXPECT_STREQ(decision_reason(msg, true, true, HeatStatus::STALE, "normal"), "heat_stale");
        msg.fire = true;
        msg.feed = 3;
        EXPECT_STREQ(
            decision_reason(msg, true, true, HeatStatus::WARNING, "normal"), "heat_limit"
        );
        msg.feed = msg.feed_req;
        EXPECT_STREQ(decision_reason(msg, true, true, HeatStatus::NORMAL, "normal"), "normal");
    }

} // namespace
} // namespace qd::auto_aim

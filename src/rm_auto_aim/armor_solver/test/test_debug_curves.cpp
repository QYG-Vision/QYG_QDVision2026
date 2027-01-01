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
    }

    TEST(DebugCurves, displays_only_aligned_instantaneous_error_and_tolerance) {
        rm_interfaces::msg::SolverDebug msg;
        const FireSample sample { { M_PI / 180.0, M_PI / 90.0 }, 0, -M_PI / 180.0, 3.0, 1.0 };
        fill_tolerance_debug(msg, sample);
        EXPECT_DOUBLE_EQ(msg.yaw_err, 0.0);
        EXPECT_NEAR(msg.pitch_err, -1.0, 1e-10);
        EXPECT_NEAR(msg.yaw_tolerance, 1.0, 1e-10);
        EXPECT_NEAR(msg.pitch_tolerance, 2.0, 1e-10);
        EXPECT_DOUBLE_EQ(msg.sample_age_ms, 3.0);
        fill_tolerance_debug(msg, std::nullopt);
        EXPECT_TRUE(std::isnan(msg.sample_age_ms));
        EXPECT_TRUE(std::isnan(msg.yaw_err));
        EXPECT_TRUE(std::isnan(msg.pitch_tolerance));
    }
} // namespace
} // namespace qd::auto_aim

#include "rm_utils/time_synchronizer.hpp"

#include <gtest/gtest.h>

using qd::utils::TimeSynchronizer;

TEST(TimeSynchronizer, RepeatedInitialStampHasInitializedTime) {
    TimeSynchronizer sync;
    EXPECT_DOUBLE_EQ(sync.sync(100, 1000.0), 1000.0);
    EXPECT_DOUBLE_EQ(sync.sync(100, 1000.02), 1000.0);
    sync.reset();
    EXPECT_DOUBLE_EQ(sync.sync(200, 2000.0), 2000.0);
    EXPECT_DOUBLE_EQ(sync.sync(200, 2000.02), 2000.0);
}

TEST(TimeSynchronizer, ReanchorsAfterMcuRestart) {
    TimeSynchronizer sync;
    EXPECT_DOUBLE_EQ(sync.sync(50000, 1000.0), 1000.0);
    EXPECT_NEAR(sync.sync(50002, 1000.002), 1000.002, 1e-9);
    EXPECT_DOUBLE_EQ(sync.sync(1, 1001.0), 1001.0);
    EXPECT_NEAR(sync.sync(3, 1001.002), 1001.002, 1e-6);
}

TEST(TimeSynchronizer, PreservesNormalCounterWrap) {
    TimeSynchronizer sync;
    EXPECT_DOUBLE_EQ(sync.sync(0xfffffffeU, 1000.0), 1000.0);
    EXPECT_NEAR(sync.sync(2, 1000.004), 1000.004, 1e-9);
    EXPECT_DOUBLE_EQ(sync.sync(2, 1000.1), 1000.004);
}

TEST(TimeSynchronizer, RepeatedStampKeepsOriginalTimeDespiteDelayedArrival) {
    TimeSynchronizer sync;
    sync.sync(100, 1000.0);
    const double original = sync.sync(105, 1000.035);
    EXPECT_NEAR(original, 1000.005, 1e-9);
    EXPECT_DOUBLE_EQ(sync.sync(105, 1000.080), original);
    EXPECT_NEAR(sync.sync(110, 1000.090), 1000.010, 1e-6);
}

TEST(TimeSynchronizer, SmallBackwardStepReanchorsOrderedStream) {
    TimeSynchronizer sync;
    sync.sync(200, 1000.0);
    sync.sync(205, 1000.005);
    EXPECT_DOUBLE_EQ(sync.sync(1, 1001.0), 1001.0);
    EXPECT_NEAR(sync.sync(2, 1001.001), 1001.001, 1e-9);
}

TEST(TimeSynchronizer, PoseMappingDropsIsolatedReorderAndRecognizesRestart) {
    using State = TimeSynchronizer::State;
    TimeSynchronizer sync;
    EXPECT_EQ(sync.map_pose(600, 1000.0).state, State::Sample);
    EXPECT_EQ(sync.map_pose(590, 1000.001).state, State::Reordered);
    EXPECT_NEAR(sync.map_pose(605, 1000.010).seconds, 1000.005, 1e-9);
    EXPECT_EQ(sync.map_pose(605, 1000.020).state, State::Duplicate);
    EXPECT_EQ(sync.map_pose(1, 1000.021).state, State::Reordered);
    EXPECT_EQ(sync.map_pose(2, 1000.022).state, State::Reordered);
    const auto restart = sync.map_pose(3, 1000.023);
    EXPECT_EQ(restart.state, State::Restart);
    EXPECT_DOUBLE_EQ(restart.seconds, 1000.023);
}

TEST(TimeSynchronizer, PoseMappingGuardsJumpsButPreservesWrapAcrossZero) {
    using State = TimeSynchronizer::State;
    TimeSynchronizer sync;
    sync.map_pose(0xfffffffeu, 1000.0);
    EXPECT_EQ(sync.map_pose(0, 1000.010).state, State::Fallback);
    EXPECT_NEAR(sync.map_pose(2, 1000.020).seconds, 1000.004, 1e-9);
    EXPECT_EQ(sync.map_pose(100000, 1000.030).state, State::Fallback);
    EXPECT_DOUBLE_EQ(sync.map_pose(100005, 1000.040).seconds, 1000.040);
    EXPECT_EQ(sync.map_pose(100010, 1001.000).state, State::Fallback);
}

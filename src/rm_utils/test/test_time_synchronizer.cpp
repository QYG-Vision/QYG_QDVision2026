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

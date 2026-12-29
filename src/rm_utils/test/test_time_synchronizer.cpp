#include "rm_utils/time_synchronizer.hpp"

#include <gtest/gtest.h>

using qd::utils::TimeSynchronizer;

TEST(TimeSynchronizer, RepeatedInitialStampHasInitializedTime) {
    TimeSynchronizer sync(TimeSynchronizer::Unit::Milliseconds);
    EXPECT_DOUBLE_EQ(sync.sync(100, 1000.0), 1000.0);
    EXPECT_DOUBLE_EQ(sync.sync(100, 1000.02), 1000.0);
    sync.reset();
    EXPECT_DOUBLE_EQ(sync.sync(200, 2000.0), 2000.0);
    EXPECT_DOUBLE_EQ(sync.sync(200, 2000.02), 2000.0);
}

TEST(TimeSynchronizer, ReanchorsAfterMcuRestart) {
    TimeSynchronizer sync(TimeSynchronizer::Unit::Milliseconds);
    EXPECT_DOUBLE_EQ(sync.sync(50000, 1000.0), 1000.0);
    EXPECT_NEAR(sync.sync(50002, 1000.002), 1000.002, 1e-9);
    EXPECT_DOUBLE_EQ(sync.sync(1, 1001.0), 1001.0);
    EXPECT_NEAR(sync.sync(3, 1001.002), 1001.002, 1e-6);
}

TEST(TimeSynchronizer, PreservesNormalCounterWrap) {
    TimeSynchronizer sync(TimeSynchronizer::Unit::Milliseconds);
    EXPECT_DOUBLE_EQ(sync.sync(0xfffffffeU, 1000.0), 1000.0);
    EXPECT_NEAR(sync.sync(2, 1000.004), 1000.004, 1e-9);
    EXPECT_DOUBLE_EQ(sync.sync(2, 1000.1), 1000.004);
}

TEST(TimeSynchronizer, RepeatedStampKeepsOriginalTimeDespiteDelayedArrival) {
    TimeSynchronizer sync(TimeSynchronizer::Unit::Milliseconds);
    sync.sync(100, 1000.0);
    const double original = sync.sync(105, 1000.035);
    EXPECT_NEAR(original, 1000.005, 1e-9);
    EXPECT_DOUBLE_EQ(sync.sync(105, 1000.080), original);
    EXPECT_NEAR(sync.sync(110, 1000.090), 1000.010, 1e-6);
}

TEST(TimeSynchronizer, SmallBackwardStepReanchorsOrderedStream) {
    TimeSynchronizer sync(TimeSynchronizer::Unit::Milliseconds);
    sync.sync(200, 1000.0);
    sync.sync(205, 1000.005);
    EXPECT_DOUBLE_EQ(sync.sync(1, 1001.0), 1001.0);
    EXPECT_NEAR(sync.sync(2, 1001.001), 1001.001, 1e-9);
}

TEST(TimeSynchronizer, PoseMappingDropsIsolatedReorderAndRecognizesRestart) {
    using State = TimeSynchronizer::State;
    TimeSynchronizer sync(TimeSynchronizer::Unit::Milliseconds);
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
    TimeSynchronizer sync(TimeSynchronizer::Unit::Milliseconds);
    sync.map_pose(0xfffffffeu, 1000.0);
    EXPECT_EQ(sync.map_pose(0, 1000.010).state, State::Fallback);
    EXPECT_NEAR(sync.map_pose(2, 1000.020).seconds, 1000.004, 1e-9);
    EXPECT_EQ(sync.map_pose(100000, 1000.030).state, State::Fallback);
    EXPECT_DOUBLE_EQ(sync.map_pose(100005, 1000.040).seconds, 1000.040);
    EXPECT_EQ(sync.map_pose(100010, 1001.000).state, State::Fallback);
}

TEST(TimeSynchronizer, MicrosecondMappingPreservesSubMillisecondIntervalsAndDuplicates) {
    using State = TimeSynchronizer::State;
    TimeSynchronizer sync;
    EXPECT_EQ(sync.map_pose(1000000, 1000.0).state, State::Sample);
    const auto next = sync.map_pose(1000375, 1000.010);
    EXPECT_EQ(next.state, State::Sample);
    EXPECT_NEAR(next.seconds, 1000.000375, 1e-9);
    const auto duplicate = sync.map_pose(1000375, 1000.020);
    EXPECT_EQ(duplicate.state, State::Duplicate);
    EXPECT_DOUBLE_EQ(duplicate.seconds, next.seconds);
    EXPECT_EQ(sync.map_pose(1000374, 1000.021).state, State::Reordered);
    EXPECT_NEAR(sync.map_pose(1001000, 1000.022).seconds, 1000.001, 1e-9);
    EXPECT_EQ(sync.map_pose(1, 1000.023).state, State::Reordered);
    EXPECT_EQ(sync.map_pose(2, 1000.024).state, State::Reordered);
    EXPECT_EQ(sync.map_pose(3, 1000.025).state, State::Restart);
    EXPECT_NEAR(sync.map_pose(503, 1000.030).seconds, 1000.0255, 1e-9);
    EXPECT_EQ(sync.map_pose(500503, 1000.031).state, State::Fallback);
    EXPECT_EQ(sync.map_pose(501503, 1000.032).state, State::Sample);
}

TEST(TimeSynchronizer, MicrosecondWrapSkipsReservedZeroWithoutLosingAnchor) {
    using State = TimeSynchronizer::State;
    TimeSynchronizer sync;
    sync.map_pose(0xfffffff0u, 100.0);
    EXPECT_EQ(sync.map_pose(0, 100.002).state, State::Fallback);
    const auto after = sync.map_pose(484, 100.003);
    EXPECT_EQ(after.state, State::Sample);
    EXPECT_NEAR(after.seconds, 100.0005, 1e-9);
}

TEST(TimeSynchronizer, MicrosecondClockRunsAcrossMultipleWraps) {
    TimeSynchronizer sync;
    // 每 10 ms 取样，模拟 9000 秒，覆盖两次回绕。起始余数保证不命中保留的零值。
    for (uint64_t i = 0; i <= 900000; ++i) {
        const double rx = 1000.0 + i * 0.010;
        const auto pose = sync.map_pose(static_cast<uint32_t>(1 + i * 10000), rx);
        ASSERT_EQ(pose.state, TimeSynchronizer::State::Sample) << i;
        ASSERT_NEAR(pose.seconds, rx, 1e-6) << i;
    }
}

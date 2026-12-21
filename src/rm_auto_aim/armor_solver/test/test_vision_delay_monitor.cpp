#include <cmath>
#include <limits>

#include <gtest/gtest.h>

#include "armor_solver/vision_delay_monitor.hpp"
#include "rm_utils/vision_state_machine.hpp"

namespace qd::auto_aim {
namespace {
constexpr std::int64_t MS = 1'000'000;

class VisionDelayTest: public ::testing::Test {
protected:
    void SetUp() override {
        frame.sequence = 42;
        frame.header.stamp.sec = 8;
        frame.header.frame_id = "camera";
        frame.timing.input_ros_ns = 8006 * MS;
        frame.timing.input_ns = 100 * MS;
        frame.timing.detect_ns = 4 * MS;
        frame.timing.pnp_ns = MS;
        frame.timing.queued_ns = 107 * MS;
        processing.popped_ns = 109 * MS;
        processing.lock_wait_ns = MS;
        processing.tf_ns = 2 * MS;
        processing.yaw_pnp_ns = MS;
        processing.tracker_ns = MS;
        processing.finished_ns = 115 * MS;
        processing.complete = true;
        processing.tracking = true;
    }

    VisionDelayMonitor monitor;
    utils::ArmorFrame frame;
    FrameProcessing processing;
};

TEST_F(VisionDelayTest, separates_input_age_and_accounts_for_each_interval_once) {
    const auto sample = monitor.record(frame, processing);
    ASSERT_TRUE(sample);
    EXPECT_EQ(sample->frame, 42U);
    EXPECT_EQ(sample->header, frame.header);
    EXPECT_TRUE(sample->tracking);
    EXPECT_DOUBLE_EQ(sample->input, 6.0);
    EXPECT_DOUBLE_EQ(sample->queue, 2.0);
    EXPECT_DOUBLE_EQ(sample->other, 3.0);
    EXPECT_DOUBLE_EQ(sample->vision, 15.0);
    EXPECT_DOUBLE_EQ(
        sample->vision,
        sample->detect + sample->pnp + sample->queue + sample->lock_wait + sample->tf
            + sample->yaw_pnp + sample->tracker + sample->other
    );
    EXPECT_FALSE(monitor.record(frame, processing));
}

TEST_F(VisionDelayTest, missing_or_future_image_stamp_does_not_corrupt_local_clock) {
    frame.header.stamp.sec = 0;
    processing.tracking = false;
    auto sample = monitor.record(frame, processing);
    ASSERT_TRUE(sample);
    EXPECT_TRUE(std::isnan(sample->input));
    EXPECT_TRUE(sample->complete);
    EXPECT_FALSE(sample->tracking);
    EXPECT_DOUBLE_EQ(sample->vision, 15.0);
    frame.header.stamp.sec = 9;
    ++frame.sequence;
    processing.finished_ns += MS;
    sample = monitor.record(frame, processing);
    ASSERT_TRUE(sample);
    EXPECT_TRUE(std::isnan(sample->input));
    EXPECT_DOUBLE_EQ(sample->vision_avg, 15.5);
}

TEST_F(VisionDelayTest, reports_tf_failure_without_counting_it_as_a_completed_frame) {
    ASSERT_TRUE(monitor.record(frame, processing));
    ++frame.sequence;
    processing.complete = false;
    processing.tf_ns = 10 * MS;
    processing.yaw_pnp_ns = 0;
    processing.tracker_ns = 0;
    processing.finished_ns += 10 * MS;
    auto sample = monitor.record(frame, processing);
    ASSERT_TRUE(sample);
    EXPECT_FALSE(sample->complete);
    EXPECT_FALSE(sample->tracking);
    EXPECT_DOUBLE_EQ(sample->tf, 10.0);
    EXPECT_TRUE(std::isnan(sample->vision));
    EXPECT_TRUE(std::isnan(sample->tracker));
    EXPECT_EQ(sample->count, 1U);
    EXPECT_DOUBLE_EQ(sample->vision_avg, 15.0);
    monitor.reset();
    sample = monitor.record(frame, processing);
    ASSERT_TRUE(sample);
    EXPECT_EQ(sample->count, 0U);
    EXPECT_TRUE(std::isnan(sample->vision_p95));
}

TEST_F(VisionDelayTest, rejects_reversed_or_overlapping_measurements) {
    auto invalid = processing;
    invalid.popped_ns = frame.timing.queued_ns - 1;
    EXPECT_FALSE(monitor.record(frame, invalid));
    invalid = processing;
    invalid.tf_ns = std::numeric_limits<std::int64_t>::max();
    EXPECT_FALSE(monitor.record(frame, invalid));
    frame.timing.pnp_ns = 4 * MS;
    EXPECT_FALSE(monitor.record(frame, processing));
    frame.timing.pnp_ns = -1;
    EXPECT_FALSE(monitor.record(frame, processing));
}

TEST_F(VisionDelayTest, computes_nearest_rank_and_expires_left_boundary) {
    std::optional<rm_interfaces::msg::VisionDelay> sample;
    for (int i = 0; i < 20; ++i) {
        ++frame.sequence;
        processing.finished_ns = (115 + 40 * i) * MS;
        frame.timing.input_ns = (100 + 39 * i) * MS;
        frame.timing.queued_ns = frame.timing.input_ns + 7 * MS;
        processing.popped_ns = frame.timing.input_ns + 9 * MS;
        sample = monitor.record(frame, processing);
        ASSERT_TRUE(sample);
    }
    EXPECT_EQ(sample->count, 20U);
    EXPECT_DOUBLE_EQ(sample->vision_avg, 24.5);
    EXPECT_DOUBLE_EQ(sample->vision_p95, 33.0);
    // 115 ms 的首帧恰好在左端点过期。
    ++frame.sequence;
    processing.finished_ns = 1115 * MS;
    frame.timing.input_ns = 1100 * MS;
    frame.timing.queued_ns = 1107 * MS;
    processing.popped_ns = 1109 * MS;
    sample = monitor.record(frame, processing);
    ASSERT_TRUE(sample);
    EXPECT_EQ(sample->count, 20U);
    EXPECT_DOUBLE_EQ(sample->vision_avg, 24.5);
}

} // namespace
} // namespace qd::auto_aim

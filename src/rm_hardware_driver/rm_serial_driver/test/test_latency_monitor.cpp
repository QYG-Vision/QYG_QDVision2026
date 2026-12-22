#include <cmath>
#include <limits>

#include <gtest/gtest.h>

#include "rm_serial_driver/latency_monitor.hpp"

namespace {
using qd::serial_driver::LatencyMonitor;
constexpr int64_t MS = 1'000'000;

/**
 * @brief 构造时钟原点不同的有效解算样本，固定规划前移 80 ms。
 * @param start_ms 本机单调时钟上的解算开始时刻，ms。
 * @param age_ms 解算开始时的图像年龄，ms。
 * @return 含 1 ms 完整求解耗时的指令。
 */
rm_interfaces::msg::GimbalCmd command(int64_t start_ms, int64_t age_ms) {
    rm_interfaces::msg::GimbalCmd cmd;
    cmd.reference_valid = true;
    cmd.solve_start_steady_ns = start_ms * MS;
    const auto ros_ms = start_ms + 5000;
    cmd.image_stamp = rclcpp::Time((ros_ms - age_ms) * MS);
    cmd.solve_start_stamp = rclcpp::Time(ros_ms * MS);
    cmd.header.stamp = rclcpp::Time((ros_ms + 80) * MS);
    cmd.solver_time_ns = MS;
    return cmd;
}

TEST(LatencyMonitor, measuresElapsedTimeIndependentlyOfReferenceAndRosClock) {
    LatencyMonitor monitor;
    const rclcpp::Time sent(6003 * MS);
    auto cmd = command(1000, 12);
    const auto first = monitor.record(cmd, sent, 1003 * MS);
    ASSERT_TRUE(first);
    EXPECT_EQ(rclcpp::Time(first->header.stamp).nanoseconds(), sent.nanoseconds());
    EXPECT_DOUBLE_EQ(first->config, 80);
    EXPECT_DOUBLE_EQ(first->image, 12);
    EXPECT_DOUBLE_EQ(first->solve, 1);
    EXPECT_DOUBLE_EQ(first->send, 3);
    EXPECT_DOUBLE_EQ(first->total, 15);
    EXPECT_DOUBLE_EQ(first->send_avg, 3);
    EXPECT_DOUBLE_EQ(first->total_avg, 15);
    EXPECT_TRUE(std::isnan(first->wait));
    EXPECT_TRUE(std::isnan(first->pc));
    EXPECT_TRUE(std::isnan(first->pc_avg));
    EXPECT_TRUE(std::isnan(first->pc_p95));
    EXPECT_TRUE(std::isnan(first->mpc));
    EXPECT_TRUE(std::isnan(first->post));
    EXPECT_TRUE(std::isnan(first->dispatch));
    EXPECT_TRUE(std::isnan(first->serial));

    cmd = command(1004, 16); // 同一图像的下一次解算，参考前移改为零
    cmd.header.stamp = cmd.solve_start_stamp;
    const auto next = monitor.record(cmd, rclcpp::Time(5999 * MS), 1007 * MS);
    ASSERT_TRUE(next);
    EXPECT_DOUBLE_EQ(next->config, 0);
    EXPECT_DOUBLE_EQ(next->send, 3);
    EXPECT_DOUBLE_EQ(next->image, 16);
    EXPECT_DOUBLE_EQ(next->total_avg, 17);
    EXPECT_DOUBLE_EQ(next->total_p95, 19);
}

TEST(LatencyMonitor, splitsCommandWithoutAddingNestedTimingsOrManualPrediction) {
    LatencyMonitor monitor;
    auto cmd = command(1000, 12);
    cmd.vision_frame = 42;
    cmd.vision_start_steady_ns = 990 * MS;
    cmd.target_ready_steady_ns = 995 * MS;
    cmd.publish_steady_ns = 1003 * MS;
    cmd.mpc_ms = 0.75;
    cmd.extra_ms = 20.0;
    const auto sample = monitor.record(cmd, rclcpp::Time(6010 * MS), 1010 * MS, 1006 * MS);
    ASSERT_TRUE(sample);
    EXPECT_EQ(sample->frame, 42U);
    EXPECT_DOUBLE_EQ(sample->pc, 20.0);
    EXPECT_DOUBLE_EQ(sample->pc_avg, 20.0);
    EXPECT_DOUBLE_EQ(sample->wait, 5.0);
    EXPECT_DOUBLE_EQ(sample->mpc, 0.75);
    EXPECT_DOUBLE_EQ(sample->post, 2.0);
    EXPECT_DOUBLE_EQ(sample->dispatch, 3.0);
    EXPECT_DOUBLE_EQ(sample->serial, 4.0);
    EXPECT_DOUBLE_EQ(sample->extra, 20.0);
    EXPECT_DOUBLE_EQ(sample->residual, -70.0);
    EXPECT_DOUBLE_EQ(sample->send, sample->solve + sample->post + sample->dispatch + sample->serial);
    EXPECT_DOUBLE_EQ(sample->send_avg, 10.0);
    EXPECT_DOUBLE_EQ(sample->total, 22.0);
}

TEST(LatencyMonitor, measures_reused_frames_per_command_and_skips_bad_pc_timing) {
    LatencyMonitor monitor;
    auto cmd = command(1000, 30);
    cmd.vision_frame = 7;
    cmd.vision_start_steady_ns = 990 * MS;
    cmd.target_ready_steady_ns = 999 * MS;
    const auto first = monitor.record(cmd, rclcpp::Time(6003 * MS), 1003 * MS);
    ASSERT_TRUE(first);
    EXPECT_DOUBLE_EQ(first->pc, 13.0);
    cmd.solve_start_steady_ns += 4 * MS;
    cmd.solve_start_stamp = rclcpp::Time(6004 * MS);
    const auto next = monitor.record(cmd, rclcpp::Time(6007 * MS), 1007 * MS);
    ASSERT_TRUE(next);
    EXPECT_EQ(next->frame, first->frame);
    EXPECT_DOUBLE_EQ(next->wait, 5.0);
    EXPECT_DOUBLE_EQ(next->pc, 17.0);
    EXPECT_DOUBLE_EQ(next->pc_avg, 15.0);
    EXPECT_DOUBLE_EQ(next->pc_p95, 17.0);
    cmd.vision_start_steady_ns = 1000 * MS;
    const auto invalid = monitor.record(cmd, rclcpp::Time(6008 * MS), 1008 * MS);
    ASSERT_TRUE(invalid);
    EXPECT_TRUE(std::isnan(invalid->pc));
    EXPECT_DOUBLE_EQ(invalid->pc_avg, 15.0);
    EXPECT_DOUBLE_EQ(invalid->send, 4.0);
}

TEST(LatencyMonitor, ignoresOnlyInvalidSegmentsAndPreservesWindow) {
    LatencyMonitor monitor;
    auto cmd = command(1000, 12);
    cmd.target_ready_steady_ns = std::numeric_limits<int64_t>::min();
    cmd.publish_steady_ns = std::numeric_limits<int64_t>::max();
    cmd.mpc_ms = 1.1;
    cmd.extra_ms = std::numeric_limits<double>::infinity();
    const auto first = monitor.record(cmd, rclcpp::Time(6003 * MS), 1003 * MS, 1002 * MS);
    ASSERT_TRUE(first);
    EXPECT_TRUE(std::isnan(first->wait));
    EXPECT_TRUE(std::isnan(first->post));
    EXPECT_TRUE(std::isnan(first->dispatch));
    EXPECT_DOUBLE_EQ(first->serial, 1.0);
    EXPECT_TRUE(std::isnan(first->mpc));
    EXPECT_TRUE(std::isnan(first->extra));

    cmd = command(1004, 16);
    cmd.target_ready_steady_ns = 1005 * MS;
    cmd.publish_steady_ns = 1005 * MS;
    const auto next = monitor.record(
        cmd, rclcpp::Time(6009 * MS), 1009 * MS, std::numeric_limits<int64_t>::min()
    );
    ASSERT_TRUE(next);
    EXPECT_TRUE(std::isnan(next->wait));
    EXPECT_DOUBLE_EQ(next->post, 0.0);
    EXPECT_TRUE(std::isnan(next->dispatch));
    EXPECT_TRUE(std::isnan(next->serial));
    EXPECT_DOUBLE_EQ(next->send_avg, 4.0);
    EXPECT_DOUBLE_EQ(next->total_avg, 18.0);
}

TEST(LatencyMonitor, rejectsInvalidAndIncompleteMeasurements) {
    LatencyMonitor monitor;
    const rclcpp::Time sent(6003 * MS);
    auto cmd = command(1000, 12);
    cmd.reference_valid = false;
    EXPECT_FALSE(monitor.record(cmd, sent, 1003 * MS));
    cmd = command(1000, -1);
    EXPECT_FALSE(monitor.record(cmd, sent, 1003 * MS));
    cmd = command(1000, 12);
    EXPECT_FALSE(monitor.record(cmd, sent, 999 * MS));
    EXPECT_FALSE(monitor.record(cmd, sent, 1000 * MS + 500));
    cmd.solve_start_steady_ns = 0;
    EXPECT_FALSE(monitor.record(cmd, sent, 1003 * MS));
    cmd = command(1000, 12);
    cmd.image_stamp = builtin_interfaces::msg::Time{};
    EXPECT_FALSE(monitor.record(cmd, sent, 1003 * MS));
    cmd = command(1000, 12);
    const auto valid = monitor.record(cmd, sent, 1003 * MS);
    ASSERT_TRUE(valid);
    EXPECT_DOUBLE_EQ(valid->send_avg, 3);
    EXPECT_DOUBLE_EQ(valid->total_avg, 15);
    EXPECT_FALSE(monitor.record(cmd, sent, 1003 * MS));
}

TEST(LatencyMonitor, computesIndependentPercentilesAndExpiresAtOneSecond) {
    LatencyMonitor monitor;
    std::optional<rm_interfaces::msg::LatencyDebug> result;
    for (int i = 1; i <= 20; ++i) {
        const int64_t start = 1000 + (i - 1) * 30;
        const int64_t sent = start + (21 - i);
        result = monitor.record(command(start, i), rclcpp::Time((sent + 5000) * MS), sent * MS);
        ASSERT_TRUE(result);
    }
    EXPECT_DOUBLE_EQ(result->send_p95, 19);
    EXPECT_DOUBLE_EQ(result->total_p95, 21);
    EXPECT_DOUBLE_EQ(result->send_avg, 10.5);
    EXPECT_DOUBLE_EQ(result->total_avg, 21);
    result = monitor.record(command(2018, 10), rclcpp::Time(7020 * MS), 2020 * MS);
    ASSERT_TRUE(result);
    // 1020 ms 的首条样本刚好过期，窗口移除发送耗时 20 ms，加入 2 ms。
    EXPECT_DOUBLE_EQ(result->send_avg, 9.6);
    EXPECT_DOUBLE_EQ(result->send_p95, 18);
    EXPECT_DOUBLE_EQ(result->total_avg, 20.55);
    monitor.reset();
    result = monitor.record(command(2022, 8), rclcpp::Time(7024 * MS), 2024 * MS);
    ASSERT_TRUE(result);
    EXPECT_DOUBLE_EQ(result->send_avg, 2);
    EXPECT_DOUBLE_EQ(result->send_p95, 2);
    EXPECT_DOUBLE_EQ(result->total_avg, 10);
    EXPECT_DOUBLE_EQ(result->total_p95, 10);
}

} // namespace

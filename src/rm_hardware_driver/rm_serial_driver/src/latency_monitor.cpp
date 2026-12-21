#include "rm_serial_driver/latency_monitor.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace qd::serial_driver {

std::optional<rm_interfaces::msg::LatencyDebug> LatencyMonitor::record(
    const rm_interfaces::msg::GimbalCmd& command,
    const rclcpp::Time& sent,
    int64_t sent_steady_ns,
    int64_t serial_start_ns
) {
    constexpr int64_t WINDOW_NS = 1'000'000'000;
    if (!command.reference_valid || command.image_stamp.sec < 0 ||
        command.solve_start_stamp.sec < 0 || command.header.stamp.sec < 0 ||
        command.solve_start_steady_ns <= 0 || sent_steady_ns < command.solve_start_steady_ns ||
        command.solver_time_ns <= 0 || sent.nanoseconds() <= 0) {
        return std::nullopt;
    }
    const auto image_ns = rclcpp::Time(command.image_stamp).nanoseconds();
    const auto start_ns = rclcpp::Time(command.solve_start_stamp).nanoseconds();
    const auto elapsed_ns = sent_steady_ns - command.solve_start_steady_ns;
    if (image_ns <= 0 || start_ns < image_ns || command.solver_time_ns > elapsed_ns) {
        return std::nullopt;
    }

    rm_interfaces::msg::LatencyDebug result;
    result.header.stamp = sent;
    result.header.frame_id = command.header.frame_id;
    result.frame = command.vision_frame;
    result.config = (rclcpp::Time(command.header.stamp).nanoseconds() - start_ns) * 1e-6;
    result.image = (start_ns - image_ns) * 1e-6;
    result.solve = command.solver_time_ns * 1e-6;
    result.send = elapsed_ns * 1e-6;
    result.total = result.image + result.send;
    result.residual = result.send - result.config;

    // 单独检查可选打点，缺失时保留其他可测区间及整条指令的统计。
    constexpr double MISSING = std::numeric_limits<double>::quiet_NaN();
    result.extra = std::isfinite(command.extra_ms) ? command.extra_ms : MISSING;
    result.mpc = command.mpc_ms > 0.0 && command.mpc_ms <= result.solve
        ? command.mpc_ms : MISSING;
    const auto ready_ns = command.target_ready_steady_ns;
    const bool ready = ready_ns > 0 && ready_ns <= command.solve_start_steady_ns;
    result.wait = ready
        ? (command.solve_start_steady_ns - ready_ns) * 1e-6 : MISSING;
    const auto input_ns = command.vision_start_steady_ns;
    result.pc = ready && input_ns > 0 && input_ns <= ready_ns
        ? (sent_steady_ns - input_ns) * 1e-6 : MISSING;

    // 已确认完整求解耗时不超过 elapsed_ns，故相加不会超过 sent_steady_ns。
    const auto solve_end_ns = command.solve_start_steady_ns + command.solver_time_ns;
    const auto publish_ns = command.publish_steady_ns;
    const bool published = solve_end_ns <= publish_ns && publish_ns <= sent_steady_ns;
    const bool serial_started = solve_end_ns <= serial_start_ns && serial_start_ns <= sent_steady_ns;
    result.post = published ? (publish_ns - solve_end_ns) * 1e-6 : MISSING;
    result.dispatch = published && serial_started && publish_ns <= serial_start_ns
        ? (serial_start_ns - publish_ns) * 1e-6 : MISSING;
    result.serial = serial_started ? (sent_steady_ns - serial_start_ns) * 1e-6 : MISSING;

    if (!samples_.empty() && sent_steady_ns <= samples_.back().sent_ns) {
        return std::nullopt;
    }
    while (!samples_.empty() && samples_.front().sent_ns <= sent_steady_ns - WINDOW_NS) {
        samples_.pop_front();
    }
    samples_.push_back({sent_steady_ns, result.send, result.total, result.pc});

    // 各段单独剔除缺失值，复用临时空间，按最近秩计算 P95。
    const auto summarize = [this](double Sample::*field, double& mean, double& p95) {
        double sum = 0.0;
        scratch_.clear();
        for (const auto& sample: samples_) {
            const double value = sample.*field;
            if (std::isfinite(value)) {
                scratch_.push_back(value);
                sum += value;
            }
        }
        if (scratch_.empty()) {
            mean = p95 = std::numeric_limits<double>::quiet_NaN();
            return;
        }
        mean = sum / scratch_.size();
        const auto rank = scratch_.begin() + (95 * scratch_.size() - 1) / 100;
        std::nth_element(scratch_.begin(), rank, scratch_.end());
        p95 = *rank;
    };
    summarize(&Sample::solve_to_send, result.send_avg, result.send_p95);
    summarize(&Sample::image_to_send, result.total_avg, result.total_p95);
    summarize(&Sample::detection_to_send, result.pc_avg, result.pc_p95);
    return result;
}

} // namespace qd::serial_driver

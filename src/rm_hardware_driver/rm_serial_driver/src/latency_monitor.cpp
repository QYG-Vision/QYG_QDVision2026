#include "rm_serial_driver/latency_monitor.hpp"

#include <algorithm>

namespace qd::serial_driver {

std::optional<rm_interfaces::msg::LatencyDebug> LatencyMonitor::record(
    const rm_interfaces::msg::GimbalCmd& command,
    const rclcpp::Time& sent,
    int64_t sent_steady_ns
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
    result.configured_delay_ms = (rclcpp::Time(command.header.stamp).nanoseconds() - start_ns) * 1e-6;
    result.image_age_ms = (start_ns - image_ns) * 1e-6;
    result.solve_to_send_ms = elapsed_ns * 1e-6;
    result.image_to_send_ms = result.image_age_ms + result.solve_to_send_ms;
    result.solver_time_ms = command.solver_time_ns * 1e-6;

    if (!samples_.empty() && sent_steady_ns <= samples_.back().sent_ns) {
        return std::nullopt;
    }
    while (!samples_.empty() && samples_.front().sent_ns <= sent_steady_ns - WINDOW_NS) {
        samples_.pop_front();
    }
    samples_.push_back({sent_steady_ns, result.image_age_ms, result.solve_to_send_ms,
                        result.image_to_send_ms, result.solver_time_ms});
    result.sample_count = static_cast<uint32_t>(samples_.size());

    // 最近秩 P95，四组分别统计，避免把两段 P95 相加。复用临时空间。
    scratch_.resize(samples_.size());
    const auto summarize = [this](double Sample::*field, double& mean, double& p95) {
        double sum = 0.0;
        size_t i = 0;
        for (const auto& sample : samples_) {
            scratch_[i++] = sample.*field;
            sum += sample.*field;
        }
        mean = sum / samples_.size();
        const auto rank = scratch_.begin() + (95 * samples_.size() - 1) / 100;
        std::nth_element(scratch_.begin(), rank, scratch_.end());
        p95 = *rank;
    };
    summarize(&Sample::image_age, result.image_age_mean_ms, result.image_age_p95_ms);
    summarize(&Sample::solve_to_send, result.solve_to_send_mean_ms, result.solve_to_send_p95_ms);
    summarize(&Sample::image_to_send, result.image_to_send_mean_ms, result.image_to_send_p95_ms);
    summarize(&Sample::solver_time, result.solver_time_mean_ms, result.solver_time_p95_ms);
    return result;
}

} // namespace qd::serial_driver

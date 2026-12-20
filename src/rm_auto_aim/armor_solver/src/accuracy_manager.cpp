#include "armor_solver/accuracy_manager.hpp"

#include <cmath>
#include <rclcpp/time.hpp>

namespace qd::auto_aim {

bool AccuracyManager::configure(const AccuracyConfig& config) {
    const auto positive = [](double x) { return std::isfinite(x) && x > 0.0; };
    if (!positive(config.horizontal_tolerance_mm) || !positive(config.vertical_tolerance_mm)
        || !positive(config.statistics_window_ms) || !positive(config.feedback_timeout_ms))
    {
        return false;
    }
    if (config.horizontal_tolerance_mm != config_.horizontal_tolerance_mm
        || config.vertical_tolerance_mm != config_.vertical_tolerance_mm
        || config.statistics_window_ms != config_.statistics_window_ms
        || config.feedback_timeout_ms != config_.feedback_timeout_ms)
    {
        reset();
        config_ = config;
    }
    return true;
}

void AccuracyManager::reset() {
    samples_.clear();
    pass_count_ = 0;
}

bool AccuracyManager::expire(Time now, int64_t ros_now_ns) {
    if (has_sample()
        && (ros_now_ns - samples_.back().stamp_ns >= config_.feedback_timeout_ms * 1e6
            || now - last_received_
                >= std::chrono::duration<double, std::milli>(config_.feedback_timeout_ms)))
    {
        reset();
        return true;
    }
    return false;
}

bool AccuracyManager::window_ready() const {
    // 左端开区间，裁剪后 span_ms 通常略短于窗口，预热要看本段首个样本。
    return samples_.size() >= 2
        && samples_.back().stamp_ns - start_ns_ >= config_.statistics_window_ms * 1e6;
}

uint8_t AccuracyManager::feed_rate_hz(int64_t armor_start_ns) const {
    if (!window_ready() || armor_start_ns <= 0 || samples_.back().stamp_ns < armor_start_ns) {
        return 1;
    }
    return static_cast<uint8_t>(1 + std::lround(19.0 * pass_count_ / samples_.size()));
}

std::optional<rm_interfaces::msg::AccuracyDebug> AccuracyManager::observe(
    const rm_interfaces::msg::TrackingDebug& sample,
    double distance_m,
    int32_t armor_index,
    Time received
) {
    if (armor_index < 0 || sample.target_id.empty() || sample.header.frame_id.empty()
        || !std::isfinite(distance_m) || distance_m <= 0.0 || sample.header.stamp.sec < 0
        || !std::isfinite(sample.yaw_total_error) || !std::isfinite(sample.pitch_total_error))
    {
        return std::nullopt;
    }
    const auto stamp_ns = rclcpp::Time(sample.header.stamp).nanoseconds();
    if (stamp_ns <= 0 || (has_sample() && stamp_ns <= samples_.back().stamp_ns)) {
        return std::nullopt;
    }

    // 采样时间跳变和本机接收中断都不得拼接两个统计窗口。
    expire(received, stamp_ns);
    if (has_sample()
        && (sample.target_id != target_id_ || sample.header.frame_id != frame_id_
            || armor_index != armor_index_))
    {
        reset();
    }
    if (!has_sample()) {
        start_ns_ = stamp_ns;
        target_id_ = sample.target_id;
        frame_id_ = sample.header.frame_id;
        armor_index_ = armor_index;
    }
    last_received_ = received;

    rm_interfaces::msg::AccuracyDebug msg;
    msg.header = sample.header;
    msg.target_id = target_id_;
    msg.selected_armor_index = armor_index;
    msg.sample_valid = true;
    msg.distance_m = distance_m;
    msg.yaw_total_error = sample.yaw_total_error;
    msg.pitch_total_error = sample.pitch_total_error;
    msg.yaw_threshold_rad = std::atan2(config_.horizontal_tolerance_mm * 0.001, distance_m);
    msg.pitch_threshold_rad = std::atan2(config_.vertical_tolerance_mm * 0.001, distance_m);
    msg.yaw_pass = std::abs(msg.yaw_total_error) <= msg.yaw_threshold_rad;
    msg.pitch_pass = std::abs(msg.pitch_total_error) <= msg.pitch_threshold_rad;
    msg.sample_pass = msg.yaw_pass && msg.pitch_pass;

    const double window_ns = config_.statistics_window_ms * 1e6;
    while (!samples_.empty() && stamp_ns - samples_.front().stamp_ns >= window_ns) {
        pass_count_ -= samples_.front().passed;
        samples_.pop_front();
    }
    samples_.push_back({ stamp_ns, msg.sample_pass });
    pass_count_ += msg.sample_pass;
    msg.statistics_window_ms = config_.statistics_window_ms;
    msg.span_ms = (stamp_ns - samples_.front().stamp_ns) * 1e-6;
    msg.sample_count = static_cast<uint32_t>(samples_.size());
    msg.pass_count = pass_count_;
    msg.pass_ratio = static_cast<double>(pass_count_) / msg.sample_count;
    msg.window_ready = window_ready();
    msg.status = msg.window_ready ? "ready" : "warming_up";
    return msg;
}
} // namespace qd::auto_aim

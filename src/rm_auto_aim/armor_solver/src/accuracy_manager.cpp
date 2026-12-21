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

const AccuracySample* AccuracyManager::current(int64_t armor_start_ns) const {
    if (!has_sample() || armor_start_ns <= 0 || samples_.back().stamp_ns < armor_start_ns) {
        return nullptr;
    }
    return &latest_;
}

uint8_t AccuracyManager::feed_rate_hz(int64_t armor_start_ns) const {
    if (!window_ready() || !current(armor_start_ns)) {
        return 1;
    }
    return static_cast<uint8_t>(1 + std::lround(19.0 * pass_count_ / samples_.size()));
}

bool AccuracyManager::observe(const TrackingMonitor::Result& sample) {
    if (sample.plate < 0 || sample.id.empty() || sample.header.frame_id.empty()
        || !std::isfinite(sample.distance_m) || sample.distance_m <= 0.0
        || sample.header.stamp.sec < 0
        || !std::isfinite(sample.yaw.err) || !std::isfinite(sample.pitch.err))
    {
        return false;
    }
    const auto stamp_ns = rclcpp::Time(sample.header.stamp).nanoseconds();
    if (stamp_ns <= 0 || (has_sample() && stamp_ns <= samples_.back().stamp_ns)) {
        return false;
    }

    // 采样时间跳变和本机接收中断都不得拼接两个统计窗口。
    expire(sample.received, stamp_ns);
    if (has_sample()
        && (sample.id != target_id_ || sample.header.frame_id != frame_id_
            || sample.plate != armor_index_))
    {
        reset();
    }
    if (!has_sample()) {
        start_ns_ = stamp_ns;
        target_id_ = sample.id;
        frame_id_ = sample.header.frame_id;
        armor_index_ = sample.plate;
    }
    last_received_ = sample.received;

    latest_.distance_m = sample.distance_m;
    latest_.yaw_err = sample.yaw.err;
    latest_.pitch_err = sample.pitch.err;
    latest_.yaw_limit = std::atan2(config_.horizontal_tolerance_mm * 0.001, sample.distance_m);
    latest_.pitch_limit = std::atan2(config_.vertical_tolerance_mm * 0.001, sample.distance_m);
    latest_.yaw_ok = std::abs(latest_.yaw_err) <= latest_.yaw_limit;
    latest_.pitch_ok = std::abs(latest_.pitch_err) <= latest_.pitch_limit;
    const bool passed = latest_.yaw_ok && latest_.pitch_ok;

    const double window_ns = config_.statistics_window_ms * 1e6;
    while (!samples_.empty() && stamp_ns - samples_.front().stamp_ns >= window_ns) {
        pass_count_ -= samples_.front().passed;
        samples_.pop_front();
    }
    samples_.push_back({ stamp_ns, passed });
    pass_count_ += passed;
    latest_.span_ms = (stamp_ns - samples_.front().stamp_ns) * 1e-6;
    latest_.count = static_cast<uint32_t>(samples_.size());
    latest_.passed = pass_count_;
    latest_.ratio = static_cast<double>(pass_count_) / latest_.count;
    latest_.ready = window_ready();
    return true;
}
} // namespace qd::auto_aim

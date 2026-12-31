#include "armor_solver/accuracy_manager.hpp"

#include <algorithm>
#include <cmath>

#include <angles/angles.h>
#include <rclcpp/time.hpp>

namespace qd::auto_aim {

bool AccuracyManager::configure(const AccuracyConfig& config) {
    const auto valid_ms = [](double ms) { return ms >= 1.0 && ms <= 60000.0; };
    if (!(config.rms_limit_deg >= 0.0 && config.rms_limit_deg <= 180.0)
        || !valid_ms(config.statistics_window_ms) || !valid_ms(config.feedback_timeout_ms)
        || config.min_feed_rate_hz < 1 || config.max_feed_rate_hz > 20
        || config.min_feed_rate_hz > config.max_feed_rate_hz)
    {
        return false;
    }
    // 仅统计时允许逐个填写阈值，启用放行前必须满足三条线的顺序。
    if (config.rms_limit_deg > 0.0
        && !(0.0 < config.rms_full_deg && config.rms_full_deg < config.rms_min_deg
             && config.rms_min_deg < config.rms_limit_deg))
    {
        return false;
    }
    if (config.statistics_window_ms != config_.statistics_window_ms
        || config.feedback_timeout_ms != config_.feedback_timeout_ms)
    {
        reset();
    }
    config_ = config;
    return true;
}

bool AccuracySample::within_limit(double rms_limit_deg) const {
    return rms_limit_deg > 0.0 && rms_limit_deg <= 180.0 && rms >= 0.0
        && rms <= angles::from_degrees(rms_limit_deg);
}

FeedRate AccuracyManager::feed_rate(const AccuracySample& sample) const {
    if (!sample.within_limit(config_.rms_limit_deg)) {
        return {};
    }
    const double width = config_.rms_min_deg - config_.rms_full_deg;
    const double remaining = config_.rms_min_deg - angles::to_degrees(sample.rms);
    const double x = std::clamp(remaining / width, 0.0, 1.0);
    const auto min_hz = config_.min_feed_rate_hz;
    const double target = min_hz + (config_.max_feed_rate_hz - min_hz) * x * x;
    const auto requested = sample.window_full ? std::lround(target) : min_hz;
    return { target, static_cast<uint8_t>(requested) };
}

void AccuracyManager::reset() {
    samples_.clear();
    latest_ = {};
    yaw_sum_ = pitch_sum_ = squared_sum_ = 0.0;
}

void AccuracyManager::accumulate(const Sample& sample, int64_t dt_ns) {
    yaw_sum_ += sample.yaw * dt_ns;
    pitch_sum_ += sample.pitch * dt_ns;
    squared_sum_ += (sample.yaw * sample.yaw + sample.pitch * sample.pitch) * dt_ns;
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

const AccuracySample* AccuracyManager::current(int64_t armor_start_ns) const {
    if (!has_sample() || armor_start_ns <= 0 || samples_.back().stamp_ns < armor_start_ns) {
        return nullptr;
    }
    return &latest_;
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
        && (sample.new_segment || sample.id != target_id_
            || sample.header.frame_id != frame_id_ || sample.plate != armor_index_))
    {
        reset();
    }
    if (!has_sample()) {
        target_id_ = sample.id;
        frame_id_ = sample.header.frame_id;
        armor_index_ = sample.plate;
    }
    last_received_ = sample.received;

    latest_.distance_m = sample.distance_m;
    latest_.yaw_err = sample.yaw.err;
    latest_.pitch_err = sample.pitch.err;

    const auto window_ns = std::llround(config_.statistics_window_ms * 1e6);
    const int64_t left = stamp_ns - window_ns;
    const int64_t dt_ns = has_sample() ? stamp_ns - samples_.back().stamp_ns : 0;
    samples_.push_back({ stamp_ns, sample.yaw.err, sample.pitch.err });
    accumulate(samples_.back(), dt_ns);
    // 队首是积分左边界。只扣除落在窗口外的部分，避免不等间隔采样造成权重偏差。
    while (samples_.front().stamp_ns < left) {
        const int64_t end = std::min(left, samples_[1].stamp_ns);
        accumulate(samples_[1], samples_.front().stamp_ns - end);
        if (end < samples_[1].stamp_ns) {
            samples_.front().stamp_ns = end;
            break;
        }
        samples_.pop_front();
    }

    const int64_t span_ns = stamp_ns - samples_.front().stamp_ns;
    latest_.span_ms = span_ns * 1e-6;
    latest_.window_full = span_ns == window_ns;
    latest_.yaw_mean = span_ns > 0 ? yaw_sum_ / span_ns : sample.yaw.err;
    latest_.pitch_mean = span_ns > 0 ? pitch_sum_ / span_ns : sample.pitch.err;
    latest_.bias = std::hypot(latest_.yaw_mean, latest_.pitch_mean);
    const double bias_sq = latest_.bias * latest_.bias;
    const double mean_sq = span_ns > 0 ? std::max(bias_sq, squared_sum_ / span_ns) : bias_sq;
    latest_.rms = std::sqrt(mean_sq);
    latest_.jitter = std::sqrt(mean_sq - bias_sq);
    return true;
}
} // namespace qd::auto_aim

#include "armor_solver/accuracy_manager.hpp"

#include <algorithm>
#include <cmath>

#include <angles/angles.h>
#include <rclcpp/time.hpp>

namespace qd::auto_aim {
namespace {
    constexpr double MAX_RATE_HZ = 20.0;
    constexpr double INITIAL_RATE_HZ = 3.0;
} // namespace

bool AccuracyManager::configure(const AccuracyConfig& config) {
    const auto valid_ms = [](double ms) { return ms >= 1.0 && ms <= 60000.0; };
    if (!(config.half_rate_rms_deg >= 0.001 && config.half_rate_rms_deg <= 180.0)
        || !valid_ms(config.statistics_window_ms) || !valid_ms(config.feedback_timeout_ms))
    {
        return false;
    }
    if (config.half_rate_rms_deg != config_.half_rate_rms_deg
        || config.statistics_window_ms != config_.statistics_window_ms
        || config.feedback_timeout_ms != config_.feedback_timeout_ms)
    {
        reset();
        config_ = config;
    }
    return true;
}

void AccuracyManager::reset() {
    clear_window();
    rate_hz_ = 0.0;
}

void AccuracyManager::clear_window() {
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

uint8_t AccuracyManager::feed_rate_hz(int64_t armor_start_ns) const {
    return current(armor_start_ns) ? static_cast<uint8_t>(std::lround(rate_hz_)) : 0;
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
    if (!has_sample() || sample.id != target_id_ || sample.header.frame_id != frame_id_) {
        clear_window();
        rate_hz_ = INITIAL_RATE_HZ;
    } else if (sample.new_segment || sample.plate != armor_index_) {
        clear_window();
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
    // 仅窗口左边界实际前移的时间可用于升速，跨过满窗时刻的那帧不计预热部分。
    const int64_t rise_ns =
        has_sample() ? std::max<int64_t>(0, left - samples_.front().stamp_ns) : 0;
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
    latest_.ready = span_ns == window_ns && samples_.size() >= 3;
    latest_.yaw_mean = span_ns > 0 ? yaw_sum_ / span_ns : sample.yaw.err;
    latest_.pitch_mean = span_ns > 0 ? pitch_sum_ / span_ns : sample.pitch.err;
    latest_.bias = std::hypot(latest_.yaw_mean, latest_.pitch_mean);
    const double bias_sq = latest_.bias * latest_.bias;
    const double mean_sq = span_ns > 0 ? std::max(bias_sq, squared_sum_ / span_ns) : bias_sq;
    latest_.rms = std::sqrt(mean_sq);
    latest_.jitter = std::sqrt(mean_sq - bias_sq);

    // 均方误差已经包含持续偏差的平方，无需再对均值单独扣速。
    const double scale = angles::from_degrees(config_.half_rate_rms_deg);
    latest_.target_hz = MAX_RATE_HZ / (1.0 + mean_sq / (scale * scale));
    if (latest_.target_hz <= rate_hz_) {
        rate_hz_ = latest_.target_hz;
    } else if (latest_.ready) {
        // 升速时间常数沿用统计窗口，按反馈时钟推进，与指令发布频率无关。
        const double alpha = -std::expm1(-static_cast<double>(rise_ns) / window_ns);
        rate_hz_ += alpha * (latest_.target_hz - rate_hz_);
    }
    return true;
}
} // namespace qd::auto_aim

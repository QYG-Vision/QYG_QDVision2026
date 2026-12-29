#include "armor_solver/accuracy_manager.hpp"

#include <algorithm>
#include <cmath>

#include <rclcpp/time.hpp>

namespace qd::auto_aim {

bool AccuracyManager::configure(const AccuracyConfig& config) {
    const auto positive = [](double x) { return std::isfinite(x) && x > 0.0; };
    if (!positive(config.horizontal_tolerance_mm) || !positive(config.vertical_tolerance_mm)
        || !positive(config.statistics_window_ms) || config.statistics_window_ms < 1.0
        || config.statistics_window_ms > 60000.0 || !positive(config.feedback_timeout_ms))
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
    last_stamp_ns_ = 0;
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
        && (ros_now_ns - last_stamp_ns_ >= config_.feedback_timeout_ms * 1e6
            || now - last_received_
                >= std::chrono::duration<double, std::milli>(config_.feedback_timeout_ms)))
    {
        reset();
        return true;
    }
    return false;
}

const AccuracySample* AccuracyManager::current(int64_t armor_start_ns) const {
    if (!has_sample() || armor_start_ns <= 0 || last_stamp_ns_ < armor_start_ns) {
        return nullptr;
    }
    return &latest_;
}

bool AccuracyManager::observe(const TrackingMonitor::Result& sample) {
    if (sample.plate < 0 || sample.id.empty() || sample.header.frame_id.empty()
        || !std::isfinite(sample.distance_m) || sample.distance_m <= 0.0
        || sample.header.stamp.sec < 0
        || (sample.evaluation_valid
            && (!std::isfinite(sample.yaw.err) || !std::isfinite(sample.pitch.err)))
        || !std::isfinite(sample.yaw.mpc_ref) || !std::isfinite(sample.pitch.mpc_ref)
        || !std::isfinite(sample.yaw.actual) || !std::isfinite(sample.pitch.actual))
    {
        return false;
    }
    const auto stamp_ns = rclcpp::Time(sample.header.stamp).nanoseconds();
    if (stamp_ns <= last_stamp_ns_) {
        return false;
    }

    // 采样时间跳变和本机接收中断都不得拼接两个统计窗口。
    expire(sample.received, stamp_ns);
    if (has_sample()
        && (!sample.evaluation_valid || sample.new_segment || sample.id != target_id_
            || sample.header.frame_id != frame_id_ || sample.plate != armor_index_))
    {
        reset();
    }
    if (!has_sample()) {
        target_id_ = sample.id;
        frame_id_ = sample.header.frame_id;
        armor_index_ = sample.plate;
    }
    last_stamp_ns_ = stamp_ns;
    last_received_ = sample.received;

    latest_.distance_m = sample.distance_m;
    // 旧协议的开火联锁继续使用含额外前移的 MPC 中点，不由 RMS 放行。
    latest_.yaw_err = std::remainder(sample.yaw.mpc_ref - sample.yaw.actual, 2.0 * M_PI);
    latest_.pitch_err = sample.pitch.mpc_ref - sample.pitch.actual;
    latest_.yaw_limit = std::atan2(config_.horizontal_tolerance_mm * 0.001, sample.distance_m);
    latest_.pitch_limit = std::atan2(config_.vertical_tolerance_mm * 0.001, sample.distance_m);
    latest_.yaw_ok = std::abs(latest_.yaw_err) <= latest_.yaw_limit;
    latest_.pitch_ok = std::abs(latest_.pitch_err) <= latest_.pitch_limit;

    // 不跨独立期望的切板时刻累计 RMS，也不让统计缺失影响原有联锁。
    if (!sample.evaluation_valid) {
        return true;
    }
    const auto window_ns = std::llround(config_.statistics_window_ms * 1e6);
    const int64_t left = stamp_ns - window_ns;
    const int64_t dt_ns = samples_.empty() ? 0 : stamp_ns - samples_.back().stamp_ns;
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

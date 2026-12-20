#include "armor_solver/tracking_monitor.hpp"

#include <algorithm>
#include <cmath>
#include <rclcpp/time.hpp>

namespace qd::auto_aim {
namespace {
constexpr int64_t WINDOW_NS = 1'000'000'000;
// 正常 4 ms 一点，跨越长时间缺口时不拼接两段轨迹。
constexpr int64_t MAX_GAP_NS = 20'000'000;
constexpr double TURN = 2.0 * M_PI;
} // namespace

void TrackingMonitor::reset() {
    plans_.clear();
    pending_.clear();
    errors_.clear();
    sums_.fill(0.0);
    new_segment_ = true;
    armor_start_ns_ = 0;
    last_stamp_ = 0;
    last_mcu_ = 0;
}

bool TrackingMonitor::record(const rm_interfaces::msg::GimbalCmd& command, int32_t armor_index) {
    const auto stamp = rclcpp::Time(command.header.stamp).nanoseconds();
    if (!command.reference_valid || stamp <= 0 || command.header.frame_id.empty()
        || !std::isfinite(command.yaw) || !std::isfinite(command.pitch)
        || !std::isfinite(command.exp_yaw) || !std::isfinite(command.exp_pitch))
    {
        reset();
        return false;
    }
    if (!plans_.empty() && (stamp <= plans_.back().stamp
        || stamp - plans_.back().stamp > MAX_GAP_NS || command.id != target_id_
        || command.header.frame_id != frame_id_)) {
        reset();
    }
    target_id_ = command.id;
    frame_id_ = command.header.frame_id;
    const bool continuous = !plans_.empty();
    // 规划可能领先实测。即使短暂切板后又切回，也不能沿用上一次的合格率。
    if (!continuous || plans_.back().armor_index != armor_index) {
        armor_start_ns_ = stamp;
    }
    plans_.push_back(
        { stamp,
          command.yaw,
          command.pitch,
          command.exp_yaw,
          command.exp_pitch,
          command.yaw_vel_rad_s,
          command.pitch_vel_rad_s,
          command.distance,
          armor_index }
    );
    while (plans_.front().stamp < stamp - WINDOW_NS) {
        plans_.pop_front();
    }
    return continuous;
}

void TrackingMonitor::enqueue(
    const rm_interfaces::msg::SerialReceiveData& feedback,
    Time received
) {
    if (plans_.empty() || !feedback.pose_valid || feedback.pose_stamp_fallback
        || feedback.header.frame_id != frame_id_ || feedback.header.stamp.sec < 0
        || !std::isfinite(feedback.yaw) || !std::isfinite(feedback.pitch))
    {
        return;
    }
    const auto stamp = rclcpp::Time(feedback.header.stamp).nanoseconds();
    if (stamp < plans_.front().stamp || stamp > plans_.back().stamp + MAX_GAP_NS
        || (!pending_.empty()
            && stamp <= rclcpp::Time(pending_.back().feedback.header.stamp).nanoseconds()))
    {
        return;
    }
    // 只等待短暂的调度错位，异常高频反馈也不能无限积压。
    constexpr size_t MAX_PENDING = 64;
    if (pending_.size() == MAX_PENDING) {
        pending_.pop_front();
    }
    pending_.push_back({ feedback, received });
}

bool TrackingMonitor::has_ready_feedback() const {
    return !pending_.empty() && !plans_.empty()
        && rclcpp::Time(pending_.front().feedback.header.stamp).nanoseconds()
        <= plans_.back().stamp;
}

std::optional<TrackingMonitor::Result> TrackingMonitor::next(bool collect_tracking) {
    while (has_ready_feedback()) {
        const auto received = pending_.front().received;
        auto result = observe(pending_.front().feedback, collect_tracking);
        pending_.pop_front();
        if (result) {
            result->received = received;
            return result;
        }
    }
    return std::nullopt;
}

std::optional<TrackingMonitor::Result> TrackingMonitor::observe(
    const rm_interfaces::msg::SerialReceiveData& feedback,
    bool collect_tracking
) {
    if (feedback.header.stamp.sec < 0) {
        return std::nullopt;
    }
    const auto stamp = rclcpp::Time(feedback.header.stamp).nanoseconds();
    if (!feedback.pose_valid || feedback.pose_stamp_fallback || feedback.header.frame_id != frame_id_
        || !std::isfinite(feedback.yaw) || !std::isfinite(feedback.pitch)
        || stamp <= last_stamp_ || plans_.empty() || stamp < plans_.front().stamp
        || stamp > plans_.back().stamp
        || (feedback.dual_yaw_feedback && last_stamp_ != 0 && feedback.mcu_timestamp == last_mcu_)) {
        return std::nullopt;
    }
    while (plans_.size() > 1 && plans_[1].stamp <= stamp) {
        // 规划可能领先反馈数十毫秒，等反馈真正经过切板时刻再切换统计窗口。
        if (plans_[0].armor_index != plans_[1].armor_index) {
            new_segment_ = true;
            errors_.clear();
            sums_.fill(0.0);
        }
        plans_.pop_front();
    }
    const auto& a = plans_.front();
    const auto& b = a.stamp == stamp ? a : plans_[1];
    if (a.armor_index != b.armor_index) {
        return std::nullopt;
    }
    const auto gap = b.stamp - a.stamp;
    const double u = gap == 0 ? 0.0 : static_cast<double>(stamp - a.stamp) / gap;
    const auto lerp = [u](double x, double y) { return x + u * (y - x); };
    const auto yaw_at = [u](double x, double y) {
        return std::remainder(x + u * std::remainder(y - x, TURN), TURN);
    };
    Result result;
    result.armor_index = a.armor_index;
    result.new_segment = new_segment_;
    new_segment_ = false;
    if (a.distance_m > 0.0 && b.distance_m > 0.0 && std::isfinite(a.distance_m)
        && std::isfinite(b.distance_m))
    {
        result.distance_m = lerp(a.distance_m, b.distance_m);
    }
    auto& s = result.sample;
    s.header = feedback.header;
    s.target_id = target_id_;
    s.plan_gap_ms = gap * 1e-6;
    s.reference_yaw = yaw_at(a.ref_yaw, b.ref_yaw);
    s.planned_yaw = yaw_at(a.yaw, b.yaw);
    s.actual_yaw = feedback.yaw;
    s.yaw_plan_error = std::remainder(s.reference_yaw - s.planned_yaw, TURN);
    s.yaw_error = std::remainder(s.planned_yaw - s.actual_yaw, TURN);
    s.yaw_total_error = std::remainder(s.reference_yaw - s.actual_yaw, TURN);
    s.reference_pitch = lerp(a.ref_pitch, b.ref_pitch);
    s.planned_pitch = lerp(a.pitch, b.pitch);
    s.actual_pitch = feedback.pitch;
    s.pitch_plan_error = s.reference_pitch - s.planned_pitch;
    s.pitch_error = s.planned_pitch - s.actual_pitch;
    s.pitch_total_error = s.reference_pitch - s.actual_pitch;
    s.yaw_velocity_error = lerp(a.yaw_rate, b.yaw_rate) - feedback.yaw_actual_vel_rad_s;
    s.pitch_velocity_error = lerp(a.pitch_rate, b.pitch_rate) - feedback.pitch_actual_vel_rad_s;

    last_stamp_ = stamp;
    last_mcu_ = feedback.mcu_timestamp;
    if (!collect_tracking) {
        errors_.clear();
        sums_.fill(0.0);
        return result;
    }
    if (!std::isfinite(s.yaw_velocity_error) || !std::isfinite(s.pitch_velocity_error)) {
        return result;
    }
    result.tracking_valid = true;
    while (!errors_.empty() && errors_.front().stamp <= stamp - WINDOW_NS) {
        for (size_t i = 0; i < sums_.size(); ++i) {
            sums_[i] -= errors_.front().squared[i];
        }
        errors_.pop_front();
    }
    Errors item {stamp, {s.yaw_error, s.pitch_error, s.yaw_velocity_error, s.pitch_velocity_error,
                         s.yaw_plan_error, s.pitch_plan_error, s.yaw_total_error, s.pitch_total_error}};
    for (size_t i = 0; i < sums_.size(); ++i) {
        item.squared[i] *= item.squared[i];
        sums_[i] += item.squared[i];
    }
    errors_.push_back(item);
    const auto rms = [this](size_t i) {
        return std::sqrt(std::max(0.0, sums_[i]) / errors_.size());
    };
    auto& r = result.stats;
    r.header = s.header;
    r.target_id = target_id_;
    r.sample_count = static_cast<uint32_t>(errors_.size());
    r.span_ms = (stamp - errors_.front().stamp) * 1e-6;
    r.yaw_rmse = rms(0);
    r.pitch_rmse = rms(1);
    r.yaw_velocity_rmse = rms(2);
    r.pitch_velocity_rmse = rms(3);
    r.yaw_plan_rmse = rms(4);
    r.pitch_plan_rmse = rms(5);
    r.yaw_total_rmse = rms(6);
    r.pitch_total_rmse = rms(7);
    return result;
}
} // namespace qd::auto_aim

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
    errors_.clear();
    sums_.fill(0.0);
    last_stamp_ = 0;
    last_mcu_ = 0;
}

void TrackingMonitor::record(const rm_interfaces::msg::GimbalCmd& command) {
    const auto stamp = rclcpp::Time(command.header.stamp).nanoseconds();
    if (!command.reference_valid || stamp <= 0 || command.header.frame_id.empty()
        || !std::isfinite(command.yaw) || !std::isfinite(command.pitch)
        || !std::isfinite(command.exp_yaw) || !std::isfinite(command.exp_pitch)
        || !std::isfinite(command.yaw_vel_rad_s) || !std::isfinite(command.pitch_vel_rad_s)) {
        reset();
        return;
    }
    if (!plans_.empty() && (stamp <= plans_.back().stamp
        || stamp - plans_.back().stamp > MAX_GAP_NS || command.id != target_id_
        || command.header.frame_id != frame_id_)) {
        reset();
    }
    target_id_ = command.id;
    frame_id_ = command.header.frame_id;
    plans_.push_back({stamp, command.yaw, command.pitch, command.exp_yaw, command.exp_pitch,
                      command.yaw_vel_rad_s, command.pitch_vel_rad_s});
    while (plans_.front().stamp < stamp - WINDOW_NS) {
        plans_.pop_front();
    }
}

std::optional<TrackingMonitor::Result> TrackingMonitor::observe(
    const rm_interfaces::msg::SerialReceiveData& feedback
) {
    const auto stamp = rclcpp::Time(feedback.header.stamp).nanoseconds();
    if (!feedback.pose_valid || feedback.pose_stamp_fallback || feedback.header.frame_id != frame_id_
        || !std::isfinite(feedback.yaw) || !std::isfinite(feedback.pitch)
        || !std::isfinite(feedback.yaw_actual_vel_rad_s)
        || !std::isfinite(feedback.pitch_actual_vel_rad_s)
        || stamp <= last_stamp_ || plans_.empty() || stamp < plans_.front().stamp
        || stamp > plans_.back().stamp
        || (feedback.dual_yaw_feedback && last_stamp_ != 0 && feedback.mcu_timestamp == last_mcu_)) {
        return std::nullopt;
    }
    while (plans_.size() > 1 && plans_[1].stamp <= stamp) {
        plans_.pop_front();
    }
    const auto& a = plans_.front();
    const auto& b = a.stamp == stamp ? a : plans_[1];
    const auto gap = b.stamp - a.stamp;
    const double u = gap == 0 ? 0.0 : static_cast<double>(stamp - a.stamp) / gap;
    const auto lerp = [u](double x, double y) { return x + u * (y - x); };
    const auto yaw_at = [u](double x, double y) {
        return std::remainder(x + u * std::remainder(y - x, TURN), TURN);
    };
    Result result;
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

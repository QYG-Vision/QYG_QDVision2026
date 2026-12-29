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

bool TrackingMonitor::record(
    const rm_interfaces::msg::GimbalCmd& command,
    const Reference& reference
) {
    const auto stamp = rclcpp::Time(command.header.stamp).nanoseconds();
    if (!command.reference_valid || stamp <= 0 || command.header.frame_id.empty()
        || !std::isfinite(command.yaw) || !std::isfinite(command.pitch)
        || !std::isfinite(reference.yaw) || !std::isfinite(reference.pitch)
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
    // 联锁只跟随 MPC 的连续板位，独立期望切板仅重置统计。
    if (!continuous || plans_.back().mpc.plate != reference.plate) {
        armor_start_ns_ = stamp;
    }
    plans_.push_back({ stamp,
                       command.yaw,
                       command.pitch,
                       command.exp_yaw,
                       command.exp_pitch,
                       command.distance,
                       reference });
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
        || (feedback.mcu_stamp_valid && last_stamp_ != 0 && feedback.mcu_timestamp == last_mcu_)) {
        return std::nullopt;
    }
    while (plans_.size() > 1 && plans_[1].stamp <= stamp) {
        // 规划可能领先反馈数十毫秒，等反馈真正经过切板时刻再切换统计窗口。
        if (!plans_[0].mpc.same_segment(plans_[1].mpc)) {
            new_segment_ = true;
            errors_.clear();
            sums_.fill(0.0);
        }
        plans_.pop_front();
    }
    const auto& a = plans_.front();
    const auto& b = a.stamp == stamp ? a : plans_[1];
    if (a.mpc.plate != b.mpc.plate) {
        return std::nullopt;
    }
    const auto gap = b.stamp - a.stamp;
    const double u = gap == 0 ? 0.0 : static_cast<double>(stamp - a.stamp) / gap;
    const auto lerp = [u](double x, double y) { return x + u * (y - x); };
    const auto yaw_at = [u](double x, double y) {
        return std::remainder(x + u * std::remainder(y - x, TURN), TURN);
    };
    Result s;
    s.plate = a.mpc.plate;
    const bool same_eval_plate = a.mpc.eval_plate == b.mpc.eval_plate;
    s.evaluation_valid = same_eval_plate && a.mpc.eval_plate == a.mpc.plate;
    constexpr double MISSING = std::numeric_limits<double>::quiet_NaN();
    s.new_segment = new_segment_;
    new_segment_ = false;
    if (a.distance_m > 0.0 && b.distance_m > 0.0 && std::isfinite(a.distance_m)
        && std::isfinite(b.distance_m))
    {
        s.distance_m = lerp(a.distance_m, b.distance_m);
    }
    s.header = feedback.header;
    s.id = target_id_;
    s.gap_ms = gap * 1e-6;
    s.yaw.ref = same_eval_plate ? yaw_at(a.ref_yaw, b.ref_yaw) : MISSING;
    s.yaw.mpc_ref = yaw_at(a.mpc.yaw, b.mpc.yaw);
    s.yaw.plan = yaw_at(a.yaw, b.yaw);
    s.yaw.actual = feedback.yaw;
    s.yaw.plan_err = std::remainder(s.yaw.mpc_ref - s.yaw.plan, TURN);
    s.yaw.track_err = std::remainder(s.yaw.plan - s.yaw.actual, TURN);
    s.yaw.err = std::remainder(s.yaw.ref - s.yaw.actual, TURN);
    s.pitch.ref = same_eval_plate ? lerp(a.ref_pitch, b.ref_pitch) : MISSING;
    s.pitch.mpc_ref = lerp(a.mpc.pitch, b.mpc.pitch);
    s.pitch.plan = lerp(a.pitch, b.pitch);
    s.pitch.actual = feedback.pitch;
    s.pitch.plan_err = s.pitch.mpc_ref - s.pitch.plan;
    s.pitch.track_err = s.pitch.plan - s.pitch.actual;
    s.pitch.err = s.pitch.ref - s.pitch.actual;

    last_stamp_ = stamp;
    last_mcu_ = feedback.mcu_timestamp;
    if (!collect_tracking || !s.evaluation_valid) {
        errors_.clear();
        sums_.fill(0.0);
        return s;
    }
    while (!errors_.empty() && errors_.front().stamp <= stamp - WINDOW_NS) {
        for (size_t i = 0; i < sums_.size(); ++i) {
            sums_[i] -= errors_.front().squared[i];
        }
        errors_.pop_front();
    }
    Errors item { stamp, { s.yaw.err, s.pitch.err } };
    for (size_t i = 0; i < sums_.size(); ++i) {
        item.squared[i] *= item.squared[i];
        sums_[i] += item.squared[i];
    }
    errors_.push_back(item);
    const auto rms = [this](size_t i) {
        return std::sqrt(std::max(0.0, sums_[i]) / errors_.size());
    };
    s.rmse_count = static_cast<uint32_t>(errors_.size());
    s.rmse_span_ms = (stamp - errors_.front().stamp) * 1e-6;
    s.yaw.rmse = rms(0);
    s.pitch.rmse = rms(1);
    return s;
}
} // namespace qd::auto_aim

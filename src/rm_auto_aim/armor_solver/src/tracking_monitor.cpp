#include "armor_solver/tracking_monitor.hpp"

#include <cmath>
#include <cstddef>
#include <rclcpp/time.hpp>

namespace qd::auto_aim {
namespace {
constexpr int64_t PLAN_HISTORY_NS = 1'000'000'000;
// 正常 4 ms 一点，跨越长时间缺口时不拼接两段轨迹。
constexpr int64_t MAX_GAP_NS = 20'000'000;
constexpr double TURN = 2.0 * M_PI;

/**
 * @brief 校验姿态和对时状态，排除重复、乱序及回退到接收时间的反馈。
 * @param feedback 电控姿态反馈。
 * @return 采样时间可用且两轴实测角有限时返回 true。
 */
bool usable_pose(const rm_interfaces::msg::SerialReceiveData& feedback) {
    using Feedback = rm_interfaces::msg::SerialReceiveData;
    const auto status = feedback.pose_sync_status;
    return (status == Feedback::POSE_NORMAL || status == Feedback::POSE_RESET)
        && feedback.pose_valid && !feedback.pose_stamp_fallback && feedback.header.stamp.sec >= 0
        && std::isfinite(feedback.yaw) && std::isfinite(feedback.pitch);
}
} // namespace

void TrackingMonitor::reset() {
    plans_.clear();
    pending_.clear();
    last_stamp_ = 0;
    last_mcu_ = 0;
}

bool TrackingMonitor::record(
    const rm_interfaces::msg::GimbalCmd& command,
    const Reference& reference
) {
    const auto& time = command.header.stamp;
    if (!command.reference_valid || time.sec < 0 || (time.sec == 0 && time.nanosec == 0)
        || command.header.frame_id.empty()
        || !std::isfinite(command.yaw) || !std::isfinite(command.pitch)
        || !std::isfinite(reference.yaw) || !std::isfinite(reference.pitch)
        || !std::isfinite(command.exp_yaw) || !std::isfinite(command.exp_pitch))
    {
        reset();
        return false;
    }
    const auto stamp = rclcpp::Time(time).nanoseconds();
    if (!plans_.empty() && (stamp <= plans_.back().stamp
        || stamp - plans_.back().stamp > MAX_GAP_NS || command.id != target_id_
        || command.header.frame_id != frame_id_)) {
        reset();
    }
    target_id_ = command.id;
    frame_id_ = command.header.frame_id;
    const bool continuous = !plans_.empty();
    // 每个规划保留所属段起点，反馈滞后或连续两次切板时仍能区分不同段。
    const auto segment_start = continuous && plans_.back().mpc.same_segment(reference)
        ? plans_.back().segment_start_ns
        : stamp;
    plans_.push_back({ stamp,
                       segment_start,
                       command.yaw,
                       command.pitch,
                       command.exp_yaw,
                       command.exp_pitch,
                       command.distance,
                       reference });
    while (plans_.front().stamp < stamp - PLAN_HISTORY_NS) {
        plans_.pop_front();
    }
    return continuous;
}

std::optional<FireSample> TrackingMonitor::fire_sample(
    const Result& aligned,
    int64_t decision_ns,
    Time received_now
) const {
    if (plans_.empty() || aligned.id != target_id_ || aligned.header.frame_id != frame_id_
        || aligned.header.stamp.sec < 0 || aligned.plate < 0)
    {
        return std::nullopt;
    }
    const auto& current = plans_.back();
    const auto stamp = rclcpp::Time(aligned.header.stamp).nanoseconds();
    if (aligned.plate != current.mpc.eval_plate || aligned.plate != current.mpc.plate
        || stamp < current.segment_start_ns || stamp > current.stamp)
    {
        return std::nullopt;
    }
    return FireSample {
        aligned.tolerance,
        aligned.yaw.err,
        aligned.pitch.err,
        (decision_ns - stamp) * 1e-6,
        std::chrono::duration<double, std::milli>(received_now - aligned.received).count()
    };
}

void TrackingMonitor::enqueue(
    const rm_interfaces::msg::SerialReceiveData& feedback,
    Time received
) {
    if (plans_.empty() || !usable_pose(feedback) || feedback.header.frame_id != frame_id_) {
        return;
    }
    const auto stamp = rclcpp::Time(feedback.header.stamp).nanoseconds();
    if (stamp <= last_stamp_ || stamp < plans_.front().stamp
        || stamp > plans_.back().stamp + MAX_GAP_NS
        || (!pending_.empty()
            && stamp <= rclcpp::Time(pending_.back().feedback.header.stamp).nanoseconds()))
    {
        return;
    }
    // 只等待短暂的调度错位，异常高频反馈也不能无限积压。
    constexpr std::size_t MAX_PENDING = 64;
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

std::optional<TrackingMonitor::Result> TrackingMonitor::next() {
    while (has_ready_feedback()) {
        const auto received = pending_.front().received;
        auto result = observe(pending_.front().feedback);
        pending_.pop_front();
        if (result) {
            result->received = received;
            return result;
        }
    }
    return std::nullopt;
}

std::optional<TrackingMonitor::Result> TrackingMonitor::observe(
    const rm_interfaces::msg::SerialReceiveData& feedback
) {
    if (!usable_pose(feedback) || feedback.header.frame_id != frame_id_) {
        return std::nullopt;
    }
    const auto stamp = rclcpp::Time(feedback.header.stamp).nanoseconds();
    if (stamp <= last_stamp_ || plans_.empty() || stamp < plans_.front().stamp
        || stamp > plans_.back().stamp
        || (feedback.dual_yaw_feedback && last_stamp_ != 0 && feedback.mcu_timestamp == last_mcu_))
    {
        return std::nullopt;
    }
    while (plans_.size() > 1 && plans_[1].stamp <= stamp) {
        plans_.pop_front();
    }
    const auto& a = plans_.front();
    const auto& b = a.stamp == stamp ? a : plans_[1];
    if (!a.mpc.same_plates(b.mpc)) {
        return std::nullopt;
    }
    const auto gap = b.stamp - a.stamp;
    const double u = gap == 0 ? 0.0 : static_cast<double>(stamp - a.stamp) / gap;
    const auto lerp = [u](double x, double y) { return x + u * (y - x); };
    const auto yaw_at = [u](double x, double y) {
        return std::remainder(x + u * std::remainder(y - x, TURN), TURN);
    };
    Result s;
    // 提前量使两条参考暂时异板时仍发布曲线，但不让异板样本参与许可判定。
    s.plate = a.mpc.plate == a.mpc.eval_plate ? a.mpc.plate : -1;
    s.new_segment = last_stamp_ < a.segment_start_ns;
    const auto& left = a.mpc.tolerance;
    const auto& right = b.mpc.tolerance;
    if (s.plate >= 0 && left.valid() && right.valid()) {
        s.tolerance = { lerp(left.yaw, right.yaw), lerp(left.pitch, right.pitch) };
    }
    if (a.distance_m > 0.0 && b.distance_m > 0.0 && std::isfinite(a.distance_m)
        && std::isfinite(b.distance_m))
    {
        s.distance_m = lerp(a.distance_m, b.distance_m);
    }
    s.header = feedback.header;
    s.id = target_id_;
    s.gap_ms = gap * 1e-6;
    s.yaw.ref = yaw_at(a.ref_yaw, b.ref_yaw);
    s.yaw.mpc_ref = yaw_at(a.mpc.yaw, b.mpc.yaw);
    s.yaw.plan = yaw_at(a.yaw, b.yaw);
    s.yaw.actual = feedback.yaw;
    s.yaw.plan_err = std::remainder(s.yaw.mpc_ref - s.yaw.plan, TURN);
    s.yaw.track_err = std::remainder(s.yaw.plan - s.yaw.actual, TURN);
    s.yaw.err = std::remainder(s.yaw.ref - s.yaw.actual, TURN);
    s.pitch.ref = lerp(a.ref_pitch, b.ref_pitch);
    s.pitch.mpc_ref = lerp(a.mpc.pitch, b.mpc.pitch);
    s.pitch.plan = lerp(a.pitch, b.pitch);
    s.pitch.actual = feedback.pitch;
    s.pitch.plan_err = s.pitch.mpc_ref - s.pitch.plan;
    s.pitch.track_err = s.pitch.plan - s.pitch.actual;
    s.pitch.err = s.pitch.ref - s.pitch.actual;

    last_stamp_ = stamp;
    last_mcu_ = feedback.mcu_timestamp;
    return s;
}
} // namespace qd::auto_aim

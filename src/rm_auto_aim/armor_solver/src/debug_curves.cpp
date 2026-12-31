#include "armor_solver/debug_curves.hpp"

#include <angles/angles.h>
#include <cmath>
#include <limits>

namespace qd::auto_aim {
namespace {
    constexpr double MISSING = std::numeric_limits<double>::quiet_NaN();

    /**
     * @brief 将单轴角差投影到对应距离的垂直平面。
     * @param error_rad 有符号总误差，rad。
     * @param distance_m 同一反馈时刻的装甲板距离，m。
     * @return 等效偏差，mm，超出前向投影范围时为 NaN。
     */
    double offset_mm(double error_rad, double distance_m) {
        if (!std::isfinite(distance_m) || distance_m <= 0.0 || std::abs(error_rad) >= M_PI / 2.0) {
            return MISSING;
        }
        return 1000.0 * distance_m * std::tan(error_rad);
    }
} // namespace

rm_interfaces::msg::TrackingDebug make_tracking_debug(const TrackingMonitor::Result& sample) {
    const auto convert = [](const TrackingMonitor::Axis& axis) {
        rm_interfaces::msg::TrackingAxis out;
        out.ref = angles::to_degrees(axis.ref);
        out.mpc_ref = angles::to_degrees(axis.mpc_ref);
        out.plan = angles::to_degrees(axis.plan);
        out.actual = angles::to_degrees(axis.actual);
        out.plan_err = angles::to_degrees(axis.plan_err);
        out.track_err = angles::to_degrees(axis.track_err);
        out.err = angles::to_degrees(axis.err);
        out.rmse = angles::to_degrees(axis.rmse);
        return out;
    };
    rm_interfaces::msg::TrackingDebug msg;
    msg.header = sample.header;
    msg.yaw = convert(sample.yaw);
    msg.pitch = convert(sample.pitch);
    return msg;
}

void fill_accuracy_debug(rm_interfaces::msg::SolverDebug& msg, const AccuracySample* sample) {
    if (!sample) {
        msg.yaw_err = msg.pitch_err = MISSING;
        msg.yaw_mm = msg.pitch_mm = MISSING;
        msg.yaw_mean = msg.pitch_mean = MISSING;
        msg.rms = msg.bias = msg.jitter = msg.rms_span_ms = MISSING;
        return;
    }
    msg.distance = sample->distance_m;
    msg.yaw_err = angles::to_degrees(sample->yaw_err);
    msg.pitch_err = angles::to_degrees(sample->pitch_err);
    msg.yaw_mm = offset_mm(sample->yaw_err, sample->distance_m);
    msg.pitch_mm = offset_mm(sample->pitch_err, sample->distance_m);
    msg.yaw_mean = angles::to_degrees(sample->yaw_mean);
    msg.pitch_mean = angles::to_degrees(sample->pitch_mean);
    msg.rms = angles::to_degrees(sample->rms);
    msg.bias = angles::to_degrees(sample->bias);
    msg.jitter = angles::to_degrees(sample->jitter);
    msg.rms_span_ms = sample->span_ms;
}

const char* fire_block_reason(
    bool tracking,
    bool valid,
    bool planned_fire,
    const AccuracySample* sample,
    double rms_limit_deg,
    const char* missing,
    HeatStatus heat
) {
    if (!tracking) {
        return "no_target";
    }
    if (!valid) {
        return "plan_failed";
    }
    if (!planned_fire) {
        return "mpc_hold";
    }
    if (!sample) {
        return missing;
    }
    if (!(rms_limit_deg > 0.0 && rms_limit_deg <= 180.0)) {
        return "rms_limit_unset";
    }
    if (!sample->within_limit(rms_limit_deg)) {
        return "rms_error";
    }
    if (heat_allows_fire(heat)) {
        return nullptr;
    }
    switch (heat) {
        case HeatStatus::UNINITIALIZED:
            return "heat_wait";
        case HeatStatus::LIMIT:
            return "heat_limit";
        case HeatStatus::OVERHEAT:
            return "overheat";
        case HeatStatus::STALE:
            return "heat_stale";
        default:
            return "heat_invalid";
    }
}

} // namespace qd::auto_aim

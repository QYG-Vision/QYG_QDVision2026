#include "armor_solver/debug_curves.hpp"

#include <angles/angles.h>
#include <cmath>
#include <limits>

namespace qd::auto_aim {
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
        return out;
    };
    rm_interfaces::msg::TrackingDebug msg;
    msg.header = sample.header;
    msg.yaw = convert(sample.yaw);
    msg.pitch = convert(sample.pitch);
    return msg;
}

void fill_tolerance_debug(
    rm_interfaces::msg::SolverDebug& msg,
    const std::optional<FireSample>& sample
) {
    constexpr double MISSING = std::numeric_limits<double>::quiet_NaN();
    msg.sample_age_ms = sample ? sample->age_ms : MISSING;
    msg.yaw_err = sample ? angles::to_degrees(sample->yaw_error) : MISSING;
    msg.pitch_err = sample ? angles::to_degrees(sample->pitch_error) : MISSING;
    const bool valid = sample && sample->tolerance.valid();
    msg.yaw_tolerance = valid ? angles::to_degrees(sample->tolerance.yaw) : MISSING;
    msg.pitch_tolerance = valid ? angles::to_degrees(sample->tolerance.pitch) : MISSING;
}

} // namespace qd::auto_aim

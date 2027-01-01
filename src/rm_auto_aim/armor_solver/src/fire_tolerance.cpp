#include "armor_solver/fire_tolerance.hpp"

#include <algorithm>

namespace qd::auto_aim {
namespace {
    constexpr double DEG_TO_RAD = 3.14159265358979323846 / 180.0;
} // namespace

PlateSize plate_size(std::string_view id, int count) {
    if (id == "outpost" || id == "base") {
        return { 0.135, 0.100 };
    }
    if (id == "1" || (count == 2 && (id == "3" || id == "4" || id == "5"))) {
        return { 0.230, 0.127 };
    }
    if (id == "2" || id == "3" || id == "4" || id == "5" || id == "sentry") {
        return { 0.135, 0.125 };
    }
    return {};
}

FireTolerance calculate_fire_tolerance(
    const ImpactPlate& plate,
    PlateSize size,
    const FireToleranceConfig& config,
    const std::function<std::optional<double>(double)>& pitch_at
) {
    const auto valid_angle = [](double deg) {
        return std::isfinite(deg) && deg >= 0.0 && deg < 90.0;
    };
    const double distance = std::hypot(plate.x, plate.y);
    const double bearing = std::atan2(plate.y, plate.x);
    const double facing = std::cos(plate.yaw - bearing);
    if (!std::isfinite(distance) || distance <= 0.0 || !std::isfinite(plate.z)
        || !std::isfinite(plate.center_pitch) || !std::isfinite(facing) || facing <= 1e-9
        || !std::isfinite(size.width) || size.width <= 0.0 || !std::isfinite(size.height)
        || size.height <= 0.0 || !valid_angle(config.norm_dispersion_yaw_degree)
        || !valid_angle(config.norm_dispersion_pitch_degree)
        || !valid_angle(config.min_fire_thres_yaw_degree)
        || !valid_angle(config.min_fire_thres_pitch_degree))
    {
        return {};
    }

    const double half_w = size.width / 2.0
        - distance * config.norm_dispersion_yaw_degree * DEG_TO_RAD / facing;
    const double half_h = size.height / 2.0
        - distance * config.norm_dispersion_pitch_degree * DEG_TO_RAD;
    const FireTolerance minimum { config.min_fire_thres_yaw_degree * DEG_TO_RAD,
                                  config.min_fire_thres_pitch_degree * DEG_TO_RAD };
    // 吉大原版使用严格大于，恰好相切时另一轴仍单独计算。
    if (half_w < 0.0 || half_h < 0.0) {
        return minimum;
    }

    // 中心和边缘统一在未加手动补偿的坐标中求差，避免跨补偿表分段。
    const auto yaw_delta = [&](double offset) {
        const double edge = std::atan2(
            plate.y + offset * std::cos(plate.yaw), plate.x - offset * std::sin(plate.yaw)
        );
        return std::abs(std::remainder(edge - bearing, 360.0 * DEG_TO_RAD));
    };
    const auto upper = pitch_at(plate.z + half_h);
    const auto lower = pitch_at(plate.z - half_h);
    if (!upper || !lower || !std::isfinite(*upper) || !std::isfinite(*lower)) {
        return {};
    }
    const double yaw = std::min(yaw_delta(half_w), yaw_delta(-half_w));
    const double pitch = std::min(
        std::abs(*upper - plate.center_pitch), std::abs(*lower - plate.center_pitch)
    );
    return { std::max(minimum.yaw, yaw), std::max(minimum.pitch, pitch) };
}

FireDecision evaluate_fire(
    const char* blocked,
    const std::optional<FireSample>& sample,
    double max_age_ms,
    HeatStatus heat,
    int64_t min_hz,
    int64_t max_hz
) {
    FireDecision result;
    result.reason = blocked;
    if (blocked) {
        return result;
    }
    if (!sample) {
        result.reason = "waiting_feedback";
        return result;
    }
    const auto fresh = [max_age_ms](double age) {
        return std::isfinite(max_age_ms) && age >= 0.0 && age < max_age_ms;
    };
    if (!fresh(sample->age_ms) || !fresh(sample->received_ms)) {
        result.reason = "feedback_timeout";
        return result;
    }
    if (!sample->tolerance.valid() || !std::isfinite(sample->yaw_error)
        || !std::isfinite(sample->pitch_error))
    {
        result.reason = "invalid_tolerance";
        return result;
    }
    const double yaw = std::abs(sample->yaw_error) / sample->tolerance.yaw;
    const double pitch = std::abs(sample->pitch_error) / sample->tolerance.pitch;
    result.ratio = std::max(yaw, pitch);
    if (result.ratio >= 1.0) {
        result.reason = yaw >= pitch ? "yaw_error" : "pitch_error";
        return result;
    }
    result.tolerance_fire = true;
    if (!heat_allows_fire(heat)) {
        switch (heat) {
            case HeatStatus::UNINITIALIZED:
                result.reason = "heat_wait";
                break;
            case HeatStatus::LIMIT:
                result.reason = "heat_limit";
                break;
            case HeatStatus::OVERHEAT:
                result.reason = "overheat";
                break;
            case HeatStatus::STALE:
                result.reason = "heat_stale";
                break;
            default:
                result.reason = "heat_invalid";
        }
    } else if (min_hz < 0 || max_hz > 20 || min_hz > max_hz) {
        result.reason = "feed_invalid";
    } else {
        result.feed_hz = static_cast<uint8_t>(min_hz);
    }
    return result;
}
} // namespace qd::auto_aim

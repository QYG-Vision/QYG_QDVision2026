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
        || !valid_angle(config.norm_dispersion_pitch_degree))
    {
        return {};
    }

    const double half_w = size.width / 2.0
        - distance * config.norm_dispersion_yaw_degree * DEG_TO_RAD / facing;
    const double half_h = size.height / 2.0
        - distance * config.norm_dispersion_pitch_degree * DEG_TO_RAD;
    if (half_w <= 0.0 || half_h <= 0.0) {
        return {};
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
    return { yaw, pitch };
}

std::optional<uint8_t> FeedRateConfig::request_hz(double future_facing_rad) const {
    const bool angles_valid = 0.0 <= full_facing_deg && full_facing_deg < low_facing_deg
        && low_facing_deg <= 90.0;
    const bool rates_valid = 0 <= min_feed_rate_hz && min_feed_rate_hz <= max_feed_rate_hz
        && max_feed_rate_hz <= 20;
    if (!angles_valid || !rates_valid || !std::isfinite(future_facing_rad)) {
        return std::nullopt;
    }

    // 余弦关于正对位置对称。按两边界之间的投影面积占比插值，最后只取整一次。
    const double full = std::cos(full_facing_deg * DEG_TO_RAD);
    const double low = std::cos(low_facing_deg * DEG_TO_RAD);
    if (full <= low) {
        return std::nullopt; // 两个角度过近，余弦在浮点精度下重合。
    }
    const double weight = std::clamp((std::cos(future_facing_rad) - low) / (full - low), 0.0, 1.0);
    return static_cast<uint8_t>(std::lround(
        min_feed_rate_hz + (max_feed_rate_hz - min_feed_rate_hz) * weight
    ));
}

FireDecision evaluate_fire(
    const char* blocked,
    const std::optional<FireSample>& sample,
    double max_age_ms,
    HeatStatus heat,
    double future_facing_rad,
    const FeedRateConfig& feed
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
    } else if (const auto hz = feed.request_hz(future_facing_rad)) {
        result.feed_hz = *hz;
    } else {
        result.reason = std::isfinite(future_facing_rad) ? "feed_invalid" : "invalid_facing";
    }
    return result;
}
} // namespace qd::auto_aim

#ifndef QD_DEVICE_HIK_SDK_TIMESTAMP_HPP
#define QD_DEVICE_HIK_SDK_TIMESTAMP_HPP

#include <chrono>
#include <cmath>
#include <cstdint>
#include <optional>

namespace qd::Device {

/**
 * @brief 从海康 SDK 主机戳估算曝光中点，自瞄与标定使用同一公式。
 * @param host_ms 当前帧的 nHostTimeStamp，系统时钟毫秒。
 * @param exposure_us 曝光时长，微秒。
 * @param wall 取帧后的系统时间，仅用于校验主机戳，允许 1 ms 取整误差。
 * @return 系统时钟上的曝光中点，戳或曝光无效时返回空值。
 */
inline std::optional<std::chrono::system_clock::time_point> hik_exposure_midpoint(
    std::int64_t host_ms,
    double exposure_us,
    std::chrono::system_clock::time_point wall
) {
    using namespace std::chrono;
    const auto wall_ms = duration_cast<milliseconds>(wall.time_since_epoch()).count();
    if (host_ms <= 0 || host_ms > wall_ms + 1 || !std::isfinite(exposure_us)
        || exposure_us <= 0.0) {
        return std::nullopt;
    }

    const duration<double, std::micro> half_exposure(exposure_us / 2.0);
    if (milliseconds(host_ms) <= half_exposure) {
        return std::nullopt;
    }
    // 只对半曝光时长做浮点换算，保留整毫秒主机戳的原始精度。
    return system_clock::time_point(milliseconds(host_ms))
        - duration_cast<system_clock::duration>(half_exposure);
}

} // namespace qd::Device

#endif // QD_DEVICE_HIK_SDK_TIMESTAMP_HPP

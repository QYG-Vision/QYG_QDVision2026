#ifndef RM_SERIAL_DRIVER_FEEDBACK_POSE_TIMING_HPP_
#define RM_SERIAL_DRIVER_FEEDBACK_POSE_TIMING_HPP_

#include <chrono>
#include <cstdint>

namespace qd::serial_driver {

struct PoseDataAge {
  bool supported = false;
  bool valid = true;
  uint8_t milliseconds = 0;
};

/**
 * @brief 解析 V3 反馈帧中的姿态数据年龄扩展。
 * @param value 反馈帧偏移 30；最高位为扩展标志，低 7 位为毫秒年龄。
 * @return 协议支持状态、姿态有效性和数据年龄；0xFF 表示姿态无效或年龄超限。
 * @note mcu_timestamp 已经是整份 INS 快照的微秒采样时刻，年龄仅用于诊断和有效性判断。
 */
inline PoseDataAge decode_pose_data_age(uint8_t value) noexcept {
  const bool supported = (value & 0x80U) != 0;
  const auto milliseconds = static_cast<uint8_t>(value & 0x7fU);
  return {supported, value == 0U || (supported && milliseconds < 127U), milliseconds};
}

/** @brief 启动时检查电控是否仍在发送毫秒计数，只诊断，不切换协议。 */
class TimestampUnitCheck {
public:
    /**
     * @brief 比较一段有效快照的 MCU 计数增量与主机单调时间，避免单帧收包抖动。
     * @param tick 原始 32 位采样计数。
     * @param received 本帧的主机接收时刻。
     * @return 首个有效窗口的计数速率接近每秒 1000 次时返回一次 true。
     */
    bool looks_like_ms(uint32_t tick, std::chrono::steady_clock::time_point received) {
        using namespace std::chrono_literals;
        if (checked_) {
            return false;
        }
        if (samples_ == 0 || received - first_rx_ > 1s || tick - last_tick_ >= 0x80000000U) {
            first_rx_ = received;
            first_tick_ = last_tick_ = tick;
            samples_ = 1;
            return false;
        }
        if (tick == last_tick_) {
            return false;
        }
        last_tick_ = tick;
        if (++samples_ < 8 || received - first_rx_ < 100ms) {
            return false;
        }

        checked_ = true;
        const double seconds = std::chrono::duration<double>(received - first_rx_).count();
        const double ticks_per_second = (tick - first_tick_) / seconds;
        return ticks_per_second >= 500.0 && ticks_per_second <= 2000.0;
    }

private:
    std::chrono::steady_clock::time_point first_rx_ {};
    uint32_t first_tick_ = 0;
    uint32_t last_tick_ = 0;
    unsigned int samples_ = 0;
    bool checked_ = false;
};

}  // namespace qd::serial_driver

#endif  // RM_SERIAL_DRIVER_FEEDBACK_POSE_TIMING_HPP_

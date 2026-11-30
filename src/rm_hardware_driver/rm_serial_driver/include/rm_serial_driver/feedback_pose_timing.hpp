#ifndef RM_SERIAL_DRIVER_FEEDBACK_POSE_TIMING_HPP_
#define RM_SERIAL_DRIVER_FEEDBACK_POSE_TIMING_HPP_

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
 * @note sample_ms 已经是整份 INS 快照的源时刻，年龄仅用于诊断和有效性判断。
 */
inline PoseDataAge decode_pose_data_age(uint8_t value) noexcept {
  const bool supported = (value & 0x80U) != 0;
  const auto milliseconds = static_cast<uint8_t>(value & 0x7fU);
  return {supported, value == 0U || (supported && milliseconds < 127U), milliseconds};
}

}  // namespace qd::serial_driver

#endif  // RM_SERIAL_DRIVER_FEEDBACK_POSE_TIMING_HPP_

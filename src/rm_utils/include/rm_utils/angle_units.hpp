#ifndef RM_UTILS_ANGLE_UNITS_HPP_
#define RM_UTILS_ANGLE_UNITS_HPP_

#include <rm_interfaces/msg/ballistic_debug.hpp>
#include <rm_interfaces/msg/gimbal_cmd.hpp>
#include <rm_interfaces/msg/measurement.hpp>
#include <rm_interfaces/msg/serial_receive_data.hpp>
#include <rm_interfaces/msg/target.hpp>

namespace qd::utils {

constexpr double kRadToDeg = 57.2957795130823208768;

inline void fillDegreeFields(rm_interfaces::msg::GimbalCmd& msg) noexcept {
  msg.yaw_deg = msg.yaw * kRadToDeg;
  msg.pitch_deg = msg.pitch * kRadToDeg;
  msg.exp_yaw_deg = msg.exp_yaw * kRadToDeg;
  msg.exp_pitch_deg = msg.exp_pitch * kRadToDeg;
  msg.yaw_diff_deg = msg.yaw_diff * kRadToDeg;
  msg.pitch_diff_deg = msg.pitch_diff * kRadToDeg;
  msg.yaw_vel_deg_s = msg.yaw_vel * kRadToDeg;
  msg.pitch_vel_deg_s = msg.pitch_vel * kRadToDeg;
  msg.target_v_yaw_deg_s = msg.target_v_yaw * kRadToDeg;
}

inline void fillDegreeFields(rm_interfaces::msg::SerialReceiveData& msg) noexcept {
  msg.roll_deg = static_cast<float>(msg.roll * kRadToDeg);
  msg.pitch_deg = static_cast<float>(msg.pitch * kRadToDeg);
  msg.yaw_deg = static_cast<float>(msg.yaw * kRadToDeg);
}

inline void fillDegreeFields(rm_interfaces::msg::Target& msg) noexcept {
  msg.yaw_deg = msg.yaw * kRadToDeg;
  msg.v_yaw_deg_s = msg.v_yaw * kRadToDeg;
}

inline void fillDegreeFields(rm_interfaces::msg::Measurement& msg) noexcept {
  msg.yaw_deg = msg.yaw * kRadToDeg;
  msg.armor_pitch_deg = msg.armor_pitch * kRadToDeg;
  msg.armor_roll_deg = msg.armor_roll * kRadToDeg;
  msg.center_yaw_deg = msg.center_yaw * kRadToDeg;
  msg.pitch_deg = msg.pitch * kRadToDeg;
}

inline void fillDegreeFields(rm_interfaces::msg::BallisticDebug& msg) noexcept {
  msg.geometric_pitch_deg = msg.geometric_pitch * kRadToDeg;
  msg.compensated_pitch_deg = msg.compensated_pitch * kRadToDeg;
  msg.delta_pitch_deg = msg.delta_pitch * kRadToDeg;
}

}  // namespace qd::utils

#endif  // RM_UTILS_ANGLE_UNITS_HPP_

#pragma once

#include <chrono>
#include <cmath>
#include <optional>

#include "armor_solver/bullet_speed_state.hpp"
#include "rm_interfaces/msg/gimbal_cmd.hpp"
#include "rm_interfaces/msg/serial_receive_data.hpp"
#include "rm_utils/common.hpp"
#include <rclcpp/time.hpp>

namespace qd::auto_aim {

// 用单调时钟检查断流，同时检查实际参与解算的 ROS 时间戳。
class FireAdviceGuard {
public:
    using Clock = std::chrono::steady_clock;

    void setObservationValid(bool valid) noexcept { observation_valid_ = valid; }

    void observe(const rm_interfaces::msg::SerialReceiveData& data, Clock::time_point received) {
        if (!BulletSpeedState::is_valid_sample(data.bullet_speed)
            || !std::isfinite(data.roll) || !std::isfinite(data.pitch) || !std::isfinite(data.yaw)) {
            received_.reset();
            return;
        }
        received_ = received;
        stamp_ = data.header.stamp;
    }

    // 只可撤销已有建议。上次有效弹速仍可供显示，但不能代替本次反馈。
    void apply(
        rm_interfaces::msg::GimbalCmd& cmd, TrackerState state, uint8_t events,
        const builtin_interfaces::msg::Time& image, const builtin_interfaces::msg::Time& pose,
        const rclcpp::Time& now, Clock::time_point steady_now, double image_timeout,
        double feedback_timeout
    ) const {
        if (!cmd.fire_advice) {
            return;
        }
        const auto fresh = [&now](const auto& stamp, double timeout) {
            if (stamp.sec < 0 || stamp.nanosec >= 1000000000u
                || (stamp.sec == 0 && stamp.nanosec == 0)) {
                return false;
            }
            const auto age = now.nanoseconds()
                - rclcpp::Time(stamp, now.get_clock_type()).nanoseconds();
            return age >= 0 && age * 1e-9 <= timeout;
        };
        if (!observation_valid_ || state != TrackerState::TRACKING || events != 0 || !received_
            || steady_now < *received_
            || steady_now - *received_ > std::chrono::duration<double>(feedback_timeout)
            || !fresh(image, image_timeout) || !fresh(stamp_, feedback_timeout)
            || !fresh(pose, feedback_timeout) || !BulletSpeedState::is_valid_sample(cmd.bullet_speed)
            || !std::isfinite(cmd.distance) || cmd.distance <= 0.0
            || !std::isfinite(cmd.yaw) || !std::isfinite(cmd.pitch)
            || !std::isfinite(cmd.exp_yaw) || !std::isfinite(cmd.exp_pitch)
            || !std::isfinite(cmd.yaw_diff) || !std::isfinite(cmd.pitch_diff)
            || !std::isfinite(cmd.yaw_vel) || !std::isfinite(cmd.pitch_vel)
            || !std::isfinite(cmd.target_v_yaw)) {
            cmd.fire_advice = false;
        }
    }

private:
    bool observation_valid_ = false;
    std::optional<Clock::time_point> received_;
    builtin_interfaces::msg::Time stamp_;
};

} // namespace qd::auto_aim

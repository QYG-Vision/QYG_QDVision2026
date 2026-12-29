#include "armor_solver/armor_solver.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace qd::auto_aim {

void Solver::update_feedback(const rm_interfaces::msg::SerialReceiveData& feedback) {
    using Feedback = rm_interfaces::msg::SerialReceiveData;
    const auto status = feedback.pose_sync_status;
    if (status == Feedback::POSE_DUPLICATE || status == Feedback::POSE_OUT_OF_ORDER) {
        return;
    }
    if ((status != Feedback::POSE_NORMAL && status != Feedback::POSE_RESET)
        || !feedback.pose_valid || feedback.pose_stamp_fallback
        || !std::isfinite(feedback.yaw) || !std::isfinite(feedback.pitch)
        || !std::isfinite(feedback.yaw_actual_vel_rad_s)
        || !std::isfinite(feedback.pitch_actual_vel_rad_s) || feedback.mode > 5
        || (feedback.dual_yaw_feedback
            && (!std::isfinite(feedback.yaw_large) || !std::isfinite(feedback.yaw_small)))) {
        feedback_.reset();
        return;
    }
    // PC 校时或 MCU 重启开启新时间段，段内只接受严格递增的时间。
    if (feedback_ && status != Feedback::POSE_RESET
        && rclcpp::Time(feedback.header.stamp).nanoseconds()
            <= rclcpp::Time(feedback_->header.stamp).nanoseconds()) {
        return;
    }
    feedback_ = feedback;
}

bool Solver::plan_mpc(const rm_interfaces::msg::Target& target,
                      const rclcpp::Time& now, rm_interfaces::msg::GimbalCmd& command) {
    command.reference_valid = false;
    command.fire_advice = false;
    const auto reject = [&](const char* reason) {
        command.reference_status = reason;
        return false;
    };
    if (mpc_config_.horizon != 100 || mpc_config_.dt != 0.01
        || !std::isfinite(fire_thresh_) || fire_thresh_ <= 0.0
        || !std::isfinite(armor_switch_guard_time_) || armor_switch_guard_time_ < 0.0
        || armor_switch_guard_time_ > mpc_config_.horizon * mpc_config_.dt) {
        return reject("invalid_mpc_config");
    }
    const double age = (now - rclcpp::Time(target.header.stamp,
                                         now.get_clock_type())).seconds();
    if (!target.tracking || !std::isfinite(age) || age < 0.0) {
        return reject("invalid_target");
    }
    auto candidates = get_armors_state(RosTarget(target));
    if (candidates.empty()) return reject("invalid_target");
    for (const auto& state: candidates) {
        if (!state.allFinite() || state[8] <= 0.0) return reject("invalid_target");
    }
    const int half = mpc_config_.horizon / 2;
    mpc_debug_.dt = mpc_config_.dt;
    mpc_debug_.mid = half;
    mpc_debug_.offsets.reserve(mpc_config_.horizon);
    mpc_debug_.plates.reserve(mpc_config_.horizon);
    mpc_debug_.yaw_refs.reserve(mpc_config_.horizon);
    mpc_debug_.pitch_refs.reserve(mpc_config_.horizon);
    const double base_delay = age + predict2send_delay_;
    const auto predict_impact = [&](std::vector<State>& states, double extra) {
        for (auto& state: states) {
            state = solve_impact_state(state, base_delay + extra);
        }
    };
    // 与济瞄 aim() 一致：每个时刻按水平距离选择最近板，再使用奇点弹道。
    int selected_index = -1;
    const auto aim = [&](const std::vector<State>& states) {
        size_t selected = 0;
        double min_distance = std::numeric_limits<double>::infinity();
        for (size_t i = 0; i < states.size(); ++i) {
            const double distance = state_to_armor_pos(states[i]).head<2>().norm();
            if (distance < min_distance) {
                selected = i;
                min_distance = distance;
            }
        }
        selected_index = static_cast<int>(selected);
        const auto point = state_to_armor_pos(states[selected]);
        if (!point.allFinite() || point.norm() < 0.01) {
            throw std::runtime_error("invalid_prediction");
        }
        const auto result = target_pos_to_aim_ypd(point);
        if (use_ballistic_compensation_
            && (!result.ballistic_debug || !result.ballistic_debug->ballistic_success)) {
            throw std::runtime_error("ballistic_failed");
        }
        return std::make_pair(result, point.norm());
    };
    const auto advance = [&](double dt) {
        for (auto& state: candidates) state = state_predict(state, dt);
    };
    std::vector<double> yaw, pitch, yaw_velocity, pitch_velocity;
    yaw.reserve(100);
    pitch.reserve(100);
    yaw_velocity.reserve(100);
    pitch_velocity.reserve(100);
    double yaw0;
    try {
        // 评价角和规划角从同一帧原始状态分别求解。零前移时直接复用中点。
        if (additional_prediction_time != 0.0) {
            auto evaluation = candidates;
            predict_impact(evaluation, 0.0);
            const auto expected = aim(evaluation);
            mpc_debug_.eval_plate = selected_index;
            command.exp_yaw = reduced_angle(expected.first.aim_ypd.yaw);
            command.exp_pitch = -expected.first.aim_ypd.pitch;
        }
        predict_impact(candidates, additional_prediction_time);
        yaw0 = aim(candidates).first.aim_ypd.yaw;
        // 原样采用济瞄 get_trajectory() 的回退和中心差分采样顺序。
        advance(-mpc_config_.dt * (half + 1));
        auto last = aim(candidates);
        advance(mpc_config_.dt);
        auto current = aim(candidates);
        int current_index = selected_index;
        for (int k = 0; k < mpc_config_.horizon; ++k) {
            advance(mpc_config_.dt);
            const auto next = aim(candidates);
            yaw.push_back(reduced_angle(current.first.aim_ypd.yaw - yaw0));
            pitch.push_back(-current.first.aim_ypd.pitch);
            mpc_debug_.offsets.push_back((k - half) * mpc_config_.dt);
            mpc_debug_.plates.push_back(current_index);
            mpc_debug_.yaw_refs.push_back(current.first.aim_ypd.yaw);
            mpc_debug_.pitch_refs.push_back(pitch.back());
            yaw_velocity.push_back(reduced_angle(next.first.aim_ypd.yaw
                - last.first.aim_ypd.yaw) / (2 * mpc_config_.dt));
            pitch_velocity.push_back(-(next.first.aim_ypd.pitch
                - last.first.aim_ypd.pitch) / (2 * mpc_config_.dt));
            if (k == half) {
                mpc_debug_.plate = current_index;
                mpc_debug_.ref_yaw = current.first.aim_ypd.yaw;
                mpc_debug_.ref_pitch = pitch.back();
                command.distance = current.second;
                if (additional_prediction_time == 0.0) {
                    mpc_debug_.eval_plate = current_index;
                    command.exp_yaw = reduced_angle(mpc_debug_.ref_yaw);
                    command.exp_pitch = mpc_debug_.ref_pitch;
                }
                command.yaw_vel = yaw_velocity.back();
                command.pitch_vel = pitch_velocity.back();
                ballistic_debug_ = current.first.ballistic_debug;
            }
            last = current;
            current = next;
            current_index = selected_index;
        }
    } catch (const std::runtime_error& error) {
        return reject(error.what());
    }
    const auto yaw_plan = yaw_mpc_->plan(yaw, &yaw_velocity);
    const auto pitch_plan = pitch_mpc_->plan(pitch, &pitch_velocity);
    // 在验收前保存完整诊断，只有 yaw 轴需要从相对角恢复到 odom 绝对角。
    mpc_debug_.yaw = yaw_mpc_->get_debug();
    mpc_debug_.yaw.output.position += yaw0;
    for (auto& position: mpc_debug_.yaw.positions) {
        position += yaw0;
    }
    mpc_debug_.pitch = pitch_mpc_->get_debug();
    if (!yaw_plan || !pitch_plan) return reject("invalid_mpc_output");
    command.yaw = std::remainder(yaw_plan->position + yaw0, 2.0 * M_PI);
    command.pitch = pitch_plan->position;
    command.yaw_vel_rad_s = yaw_plan->velocity;
    command.pitch_vel_rad_s = pitch_plan->velocity;
    command.yaw_acc_rad_s2 = yaw_plan->acceleration;
    command.pitch_acc_rad_s2 = pitch_plan->acceleration;
    // 第 52 点两轴规划误差满足阈值，且该点前后保护时间内没有切板时建议开火。
    const int fire_index = half + 2;
    const double planning_error = std::hypot(
        yaw[fire_index] - yaw_mpc_->sample_at(fire_index).position,
        pitch[fire_index] - pitch_mpc_->sample_at(fire_index).position);
    const int guard_samples = static_cast<int>(
        std::ceil(armor_switch_guard_time_ / mpc_config_.dt));
    const auto& armor_indices = mpc_debug_.plates;
    const int first_index = std::max(0, fire_index - guard_samples);
    const int last_index = std::min(
        static_cast<int>(armor_indices.size()) - 1, fire_index + guard_samples);
    const auto switch_begin = armor_indices.begin() + first_index;
    const auto switch_end = armor_indices.begin() + last_index + 1;
    const bool switching_armor = std::adjacent_find(
        switch_begin, switch_end, [](int lhs, int rhs) { return lhs != rhs; }
    ) != switch_end;
    command.fire_advice = planning_error < fire_thresh_ && !switching_armor;
    // 此处的未对时角差只供诊断，节点另用对齐后的角差调速。
    if (feedback_) {
        command.yaw_diff = std::remainder(command.yaw - feedback_->yaw, 2.0 * M_PI);
        command.pitch_diff = command.pitch - feedback_->pitch;
    }
    command.header.stamp = now + rclcpp::Duration::from_seconds(predict2send_delay_);
    command.mpc_ms = mpc_debug_.yaw.solve_time_ms + mpc_debug_.pitch.solve_time_ms;
    command.extra_ms = additional_prediction_time * 1000.0;
    command.reference_valid = true;
    command.reference_status = "valid_mpc";
    return true;
}
} // namespace qd::auto_aim

// Copyright Chen Jun 2023. Licensed under the MIT License.
//
// Additional modifications and features by Chengfu Zou, Labor. Licensed under Apache License 2.0.
//
// Copyright (C) FYT Vision Group. All rights reserved.
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include "armor_solver/armor_tracker.hpp"

#include <algorithm>
#include <utility>

namespace qd::auto_aim {
Tracker::Tracker(double max_match_distance, double max_match_yaw_diff):
    tracker_state(TrackerState::LOST),
    tracked_id(std::string("")),
    measurement(Eigen::VectorXd::Zero(Z_N)),
    target_state(Eigen::VectorXd::Zero(X_N)),
    choose_yaw_diff(DBL_MAX),
    max_match_distance_(max_match_distance),
    max_match_yaw_diff_(max_match_yaw_diff),
    detect_count_(0),
    lost_count_(0),
    state_machine_(qd::utils::VisionStateMachine::getInstance()) {}

void Tracker::init(const Armors::SharedPtr& armors_msg) noexcept {
    shape_ = {};
    geometry_history_.clear();
    geometry_recovered = false;
    if (armors_msg->armors.empty()) {
        return;
    }

    double min_distance = DBL_MAX;
    tracked_armor = armors_msg->armors[0];
    for (const auto& armor: armors_msg->armors) {
        if (armor.distance_to_image_center < min_distance) {
            min_distance = armor.distance_to_image_center;
            tracked_armor = armor;
        }
    }

    initEKF(tracked_armor);
    FYT_INFO("armor_solver", "Init EKF!");

    tracked_id = tracked_armor.number;
    tracker_state = TrackerState::DETECTING;
    state_machine_.setTrackerState(tracker_state);

    if (tracked_armor.type == "large"
        && (tracked_id == "3" || tracked_id == "4" || tracked_id == "5")) {
        tracked_armors_num = ArmorsNum::BALANCE_2;
    } else if (tracked_id == "outpost") {
        tracked_armors_num = ArmorsNum::OUTPOST_3;
    } else {
        tracked_armors_num = ArmorsNum::NORMAL_4;
    }

    computeArmorParams();
}

void Tracker::update(
    const Armors::SharedPtr& armors_msg,
    const std::vector<double>& raw_pnp_yaws
) noexcept {
    utils::AutoTimer timer("armor_solver", "Tracker::update");
    ekf_update_debug_records.clear();
    hold_update_ = false;
    geometry_recovered = false;

    // EKF predict
    Eigen::VectorXd ekf_prediction = ekf->predict();
    target_state = ekf_prediction;
    if (tracked_armors_num != NORMAL_4) {
        shape_ = {};
    }
    auto apply_shape = [&]() {
        const Eigen::Vector3d fixed(
            shape_.dimensions.x(), shape_.dimensions.y() - shape_.dimensions.x(),
            shape_.dimensions.z()
        );
        target_state.segment<3>(8) = fixed;
        ekf->fix_components<8>(fixed);
    };
    const bool was_locked = shape_.locked;
    if (was_locked) {
        apply_shape();
    }

    int armors_num_int = static_cast<int>(tracked_armors_num);

    // 匹配并更新所有同 id 装甲板（用马氏距离选择对应装甲板）
    bool matched = false;
    double best_area = 0;
    Armor best_armor;
    double best_yaw_diff = DBL_MAX;
    int frame_board_count = 0;
    for (const auto& armor: armors_msg->armors) {
        frame_board_count += armor.number == tracked_id ? 1 : 0;
    }
    // 只统计当前跟踪 ID，匹配与更新共用本帧噪声倍率。
    observation_r_scale = frame_board_count == 1 ? single_armor_r_scale : 1.0;
    struct Candidate {
        size_t index;
        int armor_index;
        int offset;
        Eigen::Vector4d z;
        double score;
        double yaw_diff;
    };
    std::vector<Candidate> candidates;
    // 仅在近期双板高度可信且分组可分时，拒绝明显属于另一组的单板。
    auto wrong_group = [&](int slot, double z) {
        const auto& stamp = armors_msg->header.stamp;
        const double age = stamp.sec + stamp.nanosec * 1e-9 - shape_.last_time;
        const double dz = shape_.dimensions.z();
        const double offset = (slot % 2 == 0 ? -0.5 : 0.5) * dz;
        const double height = z - shape_.mean_height;
        return shape_.locked && age >= 0 && age < 0.15 && std::abs(dz) > 0.035
            && std::abs(height + offset) < 0.02 && std::abs(height - offset) > 0.03;
    };
    auto accept = [&](const Candidate& candidate, const RobotStateEKF::JointEstimate* joint) {
        const auto& [message_armor_index, current_armor_index, best_offset, measurement_candidate,
                     min_mahalanobis, min_yaw_diff] = candidate;
        const auto& armor = armors_msg->armors[message_armor_index];
        const auto& p = armor.pose.position;
        const double yaw = measurement_candidate(3);
        const double raw_pnp_yaw = message_armor_index < raw_pnp_yaws.size()
            ? raw_pnp_yaws[message_armor_index]
            : yaw;
        const auto& prior = target_state;
        this->measurement = measurement_candidate;

        // 设置对应装甲板的观测模型
        Measure h(best_offset, armors_num_int);
        this->ekf->setMeasureFunc(h);

        EkfUpdateDebugRecord debug_record;
        if (collect_ekf_update_debug) {
            debug_record.frame_board_count = frame_board_count;
            debug_record.update_index = static_cast<int>(ekf_update_debug_records.size());
            debug_record.armor_index = current_armor_index;
            debug_record.best_offset = best_offset;
            debug_record.prior_state = prior;
            debug_record.measurement_armor_position = Eigen::Vector3d(p.x, p.y, p.z);
            debug_record.measurement_yaw = yaw;
            debug_record.raw_pnp_yaw = raw_pnp_yaw;
            debug_record.optimized_yaw = yaw;
            debug_record.mahalanobis = min_mahalanobis;

            double predicted_measurement[Z_N];
            h(prior.data(), predicted_measurement);
            const double horizontal_distance =
                predicted_measurement[2] * std::cos(predicted_measurement[1]);
            debug_record.predicted_armor_position = Eigen::Vector3d(
                horizontal_distance * std::cos(predicted_measurement[0]),
                horizontal_distance * std::sin(predicted_measurement[0]),
                predicted_measurement[2] * std::sin(predicted_measurement[1])
            );
            debug_record.predicted_armor_yaw = predicted_measurement[3];
            const Eigen::Map<const Eigen::Vector4d> predicted_measurement_vector(
                predicted_measurement
            );
            debug_record.innovation = measurement_candidate - predicted_measurement_vector;
            debug_record.innovation(0) = reduced_angle(debug_record.innovation(0));
            debug_record.innovation(3) = reduced_angle(debug_record.innovation(3));
        }
        if (!joint) {
            target_state = this->ekf->update(measurement);
        }
        if (collect_ekf_update_debug) {
            debug_record.nis = joint ? joint->nis : this->ekf->getNIS();
            debug_record.posterior_state = joint ? Eigen::VectorXd(joint->state) : target_state;
            ekf_update_debug_records.emplace_back(std::move(debug_record));
        }

        matched = true;

        // 记录面积最大的装甲板用于可视化与决策
        if (armor.area > best_area) {
            best_area = armor.area;
            best_armor = armor;
            best_yaw_diff = min_yaw_diff;
        }
    };

    int armor_index = 0;

    for (size_t message_armor_index = 0; message_armor_index < armors_msg->armors.size();
         ++message_armor_index) {
        const auto& armor = armors_msg->armors[message_armor_index];
        if (armor.number != tracked_id) {
            continue;
        }

        const int current_armor_index = armor_index++;

        const double yaw = orientationToYaw(armor.pose.orientation);

        auto p = armor.pose.position;
        double center_yaw = std::atan2(p.y, p.x);
        double pitch = std::atan2(p.z, std::sqrt(p.x * p.x + p.y * p.y));
        double distance = std::sqrt(p.x * p.x + p.y * p.y + p.z * p.z);
        Eigen::Vector4d measurement_candidate(center_yaw, pitch, distance, yaw);

        // 遍历所有候选装甲板位，选择马氏距离最小的对应关系
        int best_offset = -1;
        double min_mahalanobis = DBL_MAX;
        double min_yaw_diff = DBL_MAX;
        int nearest_offset = -1;
        double nearest_position_diff = DBL_MAX;
        double nearest_yaw_diff = 0.0;
        double nearest_mahalanobis = 0.0;
        int position_rejections = 0;
        int yaw_rejections = 0;
        int nonfinite_rejections = 0;
        for (int i = 0; i < armors_num_int; ++i) {
            Measure h(i, armors_num_int);
            this->ekf->setMeasureFunc(h);

            double mahalanobis = this->ekf->calculateMahalanobisDistance(measurement_candidate);
            double predicted_yaw = reduced_angle(target_state(6) + i * 2.0 * M_PI / armors_num_int);
            double yaw_diff = std::abs(reduced_angle(predicted_yaw - yaw));

            // 先按物理位置和朝向筛选，再在合法板位中比较马氏距离。
            double predicted_measurement[Z_N];
            h(target_state.data(), predicted_measurement);
            const double horizontal_distance =
                predicted_measurement[2] * std::cos(predicted_measurement[1]);
            const Eigen::Vector3d predicted_position(
                horizontal_distance * std::cos(predicted_measurement[0]),
                horizontal_distance * std::sin(predicted_measurement[0]),
                predicted_measurement[2] * std::sin(predicted_measurement[1])
            );
            const double position_diff =
                (predicted_position - Eigen::Vector3d(p.x, p.y, p.z)).norm();
            if (!std::isfinite(mahalanobis) || !std::isfinite(position_diff)
                || !std::isfinite(yaw_diff)) {
                ++nonfinite_rejections;
                continue;
            }
            // 诊断保留同一最近板位的残差，不能打印只在匹配成功后更新的哨兵值。
            if (position_diff < nearest_position_diff) {
                nearest_offset = i;
                nearest_position_diff = position_diff;
                nearest_yaw_diff = yaw_diff;
                nearest_mahalanobis = mahalanobis;
            }
            position_rejections += position_diff > max_match_distance_ ? 1 : 0;
            yaw_rejections += yaw_diff > max_match_yaw_diff_ ? 1 : 0;
            if (position_diff > max_match_distance_ || yaw_diff > max_match_yaw_diff_) {
                continue;
            }

            if (frame_board_count == 1 && wrong_group(i, p.z)) {
                continue;
            }
            if (frame_board_count == 2) {
                candidates.push_back({ message_armor_index, current_armor_index, i,
                                       measurement_candidate, mahalanobis, yaw_diff });
            }
            if (mahalanobis < min_mahalanobis) {
                min_mahalanobis = mahalanobis;
                min_yaw_diff = yaw_diff;
                best_offset = i;
            }
        }

        // 异常状态，有同 id 却匹配不到
        if (best_offset < 0) {
            if (nearest_offset >= 0) {
                FYT_WARN(
                    "armor_solver",
                    "Armor {} rejected: nearest slot {}, distance {:.3f}/{:.3f} m, "
                    "yaw {:.3f}/{:.3f} rad, md {:.3f}; rejected slots "
                    "position={}, yaw={}, nonfinite={}",
                    armor.number,
                    nearest_offset,
                    nearest_position_diff,
                    max_match_distance_,
                    nearest_yaw_diff,
                    max_match_yaw_diff_,
                    nearest_mahalanobis,
                    position_rejections,
                    yaw_rejections,
                    nonfinite_rejections
                );
            } else {
                FYT_WARN(
                    "armor_solver",
                    "Armor {} rejected: all {} slots have nonfinite residuals or distances",
                    armor.number,
                    nonfinite_rejections
                );
            }
            continue;
        }

        if (frame_board_count != 2) {
            accept({ message_armor_index, current_armor_index, best_offset, measurement_candidate,
                     min_mahalanobis, min_yaw_diff }, nullptr);
        }
    }

    // 双板先联合关联，再一次性提交后验，避免第一块板改变第二块板的匹配条件。
    const bool check_pair = frame_board_count == 2 && tracked_armors_num == NORMAL_4
        && (tracker_state == TrackerState::TRACKING || tracker_state == TrackerState::TEMP_LOST);
    if (!check_pair) {
        geometry_history_.clear();
        shape_.conflicts = 0;
        if (!shape_.locked) {
            shape_ = {};
        }
    } else if (candidates.empty()) {
        geometry_recovered = update_geometry(*armors_msg, -1, true);
    }
    if (!candidates.empty()) {
        const Candidate* first = nullptr;
        const Candidate* second = nullptr;
        RobotStateEKF::JointEstimate best;
        double best_score = DBL_MAX;
        for (const auto& a: candidates) {
            for (const auto& b: candidates) {
                const int gap = std::abs(a.offset - b.offset);
                if (a.armor_index >= b.armor_index || (gap != 1 && gap != armors_num_int - 1)) {
                    continue;
                }
                const double spacing = (b.offset - a.offset) * 2.0 * M_PI / armors_num_int;
                if (std::abs(reduced_angle(b.z(3) - a.z(3) - spacing)) > max_match_yaw_diff_) {
                    continue;
                }
                RobotStateEKF::JointEstimate estimate;
                if (ekf->evaluate_pair(
                        Measure(a.offset, armors_num_int), a.z,
                        Measure(b.offset, armors_num_int), b.z, estimate
                    ) && estimate.nis < best_score) {
                    best_score = estimate.nis;
                    best = estimate;
                    first = &a;
                    second = &b;
                }
            }
        }
        if (check_pair) {
            geometry_recovered = update_geometry(*armors_msg, first ? first->offset : -1, false);
        }
        if (geometry_recovered || hold_update_) {
            // 已恢复或正在等待连续几何确认，不能再提交原候选。
            matched = geometry_recovered;
        } else if (first && second) {
            accept(*first, &best);
            accept(*second, &best);
            ekf->apply_pair(best);
            target_state = best.state;
        } else {
            // 无合法组合时，仅使用匹配代价最低的一块板。
            const Candidate* single = nullptr;
            for (const auto& candidate: candidates) {
                const double z = armors_msg->armors[candidate.index].pose.position.z;
                if (!wrong_group(candidate.offset, z)
                    && (!single || candidate.score < single->score)) {
                    single = &candidate;
                }
            }
            if (single) {
                accept(*single, nullptr);
            }
        }
    }

    if (geometry_recovered) {
        matched = true;
        best_armor = tracked_armor;
        best_yaw_diff = choose_yaw_diff;
    }
    if (!was_locked && shape_.locked && matched) {
        apply_shape();
        for (auto& record: ekf_update_debug_records) {
            record.posterior_state.segment<3>(8) = target_state.segment<3>(8);
        }
    }

    const int accepted_update_count = static_cast<int>(ekf_update_debug_records.size());
    for (auto& record: ekf_update_debug_records) {
        record.accepted_update_count = accepted_update_count;
    }

    // 首次发现与可信双板冲突时暂缓提交，给下一帧确认机会，不立即判丢。
    if (!matched && hold_update_ && shape_.conflicts == 1
        && tracker_state == TrackerState::TRACKING) {
        computeArmorParams();
        return;
    }
    updateTracker(matched);
    if (!matched) {
        computeArmorParams();
        return;
    }

    tracked_armor = best_armor;
    choose_yaw_diff = best_yaw_diff;

    // 状态约束
    target_state(5) = 0.0; // v_zc 始终为 0
    target_state(6) = reduced_angle(target_state(6)); // yaw
    target_state(8) = std::clamp(target_state(8), 0.1, 0.4); // r
    target_state(9) = std::clamp(target_state(9), -0.2, 0.2); // dr
    target_state(10) = std::clamp(target_state(10), -0.3, 0.3); // dz1
    target_state(11) = std::clamp(target_state(11), -0.3, 0.3); // dz2

    // 前哨站特殊处理
    if (tracked_armors_num == ArmorsNum::OUTPOST_3) {
        auto v_yaw = target_state(7);
        if (std::abs(v_yaw) > 2.0) {
            target_state(7) = (v_yaw > 0) ? OUTPOST_SPEED : -OUTPOST_SPEED;
        }

        target_state(8) = OUTPOST_RADIUS; // 固定半径
        target_state(9) = 0.0; // 前哨战半径相等，无 dr
    }

    ekf->setState(target_state);
    computeArmorParams();

    // 更新装甲板数量类型
    if (tracked_armor.type == "large"
        && (tracked_id == "3" || tracked_id == "4" || tracked_id == "5")) {
        tracked_armors_num = ArmorsNum::BALANCE_2;
    } else if (tracked_id == "outpost") {
        tracked_armors_num = ArmorsNum::OUTPOST_3;
    } else {
        tracked_armors_num = ArmorsNum::NORMAL_4;
    }
}

void Tracker::learn_shape(const Eigen::Vector3d& dimensions, double height, double time) {
    if (shape_.locked) {
        return;
    }
    if (!dimensions.allFinite() || !std::isfinite(height)
        || dimensions.head<2>().minCoeff() < 0.1 || dimensions.head<2>().maxCoeff() > 0.4
        || std::abs(dimensions.y() - dimensions.x()) > 0.2 || std::abs(dimensions.z()) > 0.3) {
        shape_ = {};
        return;
    }
    const Eigen::Vector3d delta = dimensions - shape_.dimensions;
    if (time <= shape_.last_time || time - shape_.last_time > 0.06
        || delta.head<2>().norm() > 0.04 || std::abs(delta.z()) > 0.02
        || std::abs(height - shape_.mean_height) > 0.04) {
        shape_ = {};
    }
    ++shape_.samples;
    shape_.dimensions += (dimensions - shape_.dimensions) / shape_.samples;
    shape_.mean_height += (height - shape_.mean_height) / shape_.samples;
    shape_.last_time = time;
    shape_.locked = shape_.samples >= 6;
    if (shape_.locked) {
        FYT_INFO(
            "armor_solver", "Shape locked {}: even={:.3f}, odd={:.3f}, dz={:.3f}",
            tracked_id, shape_.dimensions.x(), shape_.dimensions.y(), shape_.dimensions.z()
        );
    }
}

bool Tracker::update_geometry(const Armors& frame, int pair_offset, bool rejected) {
    // 试验门限：角度用 rad，距离用 m，时间用 s。
    constexpr double MAX_ANGLE_ERROR = 0.25;
    constexpr double MAX_CENTER_GAP = 0.10;
    constexpr double MAX_INTERVAL = 0.06;
    constexpr double MAX_SPEED = 8.0;
    constexpr double MAX_SPIN = 20.0;
    const double time = frame.header.stamp.sec + frame.header.stamp.nanosec * 1e-9;
    auto invalidate = [&]() {
        geometry_history_.clear();
        shape_.conflicts = 0;
        if (!shape_.locked) {
            shape_ = {};
        }
        return false;
    };
    if (!geometry_history_.empty()) {
        const double dt = time - geometry_history_.back().time;
        if (dt <= 0.0 || dt > MAX_INTERVAL) {
            geometry_history_.clear();
            shape_.conflicts = 0;
            if (dt <= 0.0) {
                return invalidate();
            }
        }
    }
    if (!shape_.locked && pair_offset < 0 && (!rejected || geometry_history_.empty())) {
        return invalidate();
    }

    const Armor* plates[2] {};
    int count = 0;
    for (const auto& armor: frame.armors) {
        if (armor.number == tracked_id) {
            if (count == 2 || armor.type != tracked_armor.type) {
                return invalidate();
            }
            plates[count++] = &armor;
        }
    }
    if (count != 2 || !target_state.allFinite()) {
        return invalidate();
    }
    const double a = orientationToYaw(plates[0]->pose.orientation);
    const double b = orientationToYaw(plates[1]->pose.orientation);
    const double angle = reduced_angle(b - a);
    const int step = angle > 0.0 ? 1 : -1;
    const double error = angle - step * M_PI / 2.0;
    if (!std::isfinite(error) || std::abs(error) > MAX_ANGLE_ERROR) {
        return invalidate();
    }
    const auto& pa = plates[0]->pose.position;
    const auto& pb = plates[1]->pose.position;
    const double height = 0.5 * (pa.z + pb.z);
    const double dz = pb.z - pa.z;
    // 两板法线相差约 90 度。由 Pb-Pa = ra*na-rb*nb 独立解算两组半径。
    const double dx = pb.x - pa.x;
    const double dy = pb.y - pa.y;
    const double det = std::sin(b - a);
    const double ra = (dx * std::sin(b) - dy * std::cos(b)) / det;
    const double rb = (dx * std::sin(a) - dy * std::cos(a)) / det;
    const double r = target_state(8);
    const double odd_r = r + target_state(9);
    if (std::min(r, odd_r) < 0.1 || std::max(r, odd_r) > 0.4) {
        return invalidate();
    }
    auto center = [&](int index, int slot, double yaw) -> Eigen::Vector3d {
        const auto& p = plates[index]->pose.position;
        const double radius = slot % 2 == 0 ? r : odd_r;
        return { p.x + radius * std::cos(yaw), p.y + radius * std::sin(yaw),
                 p.z - (slot % 2) * target_state(10) };
    };

    // 用历史半径和高度差反推两个车心，按几何一致性和观测相位连续性选择板位。
    double best_cost = DBL_MAX;
    int fitted_slot = -1;
    GeometrySample sample { time, Eigen::Vector3d::Zero(), 0.0 };
    for (int slot = 0; slot < 4; ++slot) {
        if (!shape_.locked && !rejected && slot != pair_offset) {
            continue;
        }
        if (shape_.locked) {
            const double expected = (slot % 2 == 0 ? 1.0 : -1.0) * shape_.dimensions.z();
            if (std::abs(dz - expected) > 0.035
                || std::abs(std::hypot(dx, dy) - std::hypot(r, odd_r)) > 0.06) {
                continue;
            }
        }
        const int other = (slot + step + 4) % 4;
        const auto c1 = center(0, slot, a);
        const auto c2 = center(1, other, b);
        const double gap = (c1 - c2).norm();
        if (!std::isfinite(gap) || gap > MAX_CENTER_GAP) {
            continue;
        }
        double yaw = reduced_angle(a + 0.5 * error - slot * M_PI / 2.0);
        double phase_change = reduced_angle(yaw - target_state(6));
        if (!geometry_history_.empty()) {
            const double previous = geometry_history_.back().yaw;
            phase_change = reduced_angle(yaw - previous);
            yaw = previous + phase_change;
        }
        const double cost = gap + 0.025 * std::abs(phase_change);
        if (cost < best_cost) {
            fitted_slot = slot;
            best_cost = cost;
            sample.center = 0.5 * (c1 + c2);
            sample.yaw = yaw;
        }
    }
    if (best_cost == DBL_MAX) {
        hold_update_ = shape_.locked && pair_offset >= 0;
        return invalidate();
    }
    if (!geometry_history_.empty()) {
        const auto& last = geometry_history_.back();
        const double dt = time - last.time;
        if ((sample.center - last.center).norm() > MAX_SPEED * dt + 0.06
            || std::abs(sample.yaw - last.yaw) > MAX_SPIN * dt + 0.12) {
            if (rejected || shape_.locked) {
                hold_update_ = shape_.locked;
                return invalidate();
            }
            geometry_history_.clear();
        }
    }
    bool recover = rejected;
    if (shape_.locked) {
        const double xy_error = std::hypot(
            sample.center.x() - target_state(0), sample.center.y() - target_state(2)
        );
        const bool swapped = pair_offset >= 0 && fitted_slot % 2 != pair_offset % 2
            && (std::abs(shape_.dimensions.z()) > 0.035 || std::abs(r - odd_r) > 0.04);
        const bool conflict = swapped || xy_error > 0.12
            || std::abs(sample.center.z() - target_state(4)) > 0.04
            || std::abs(reduced_angle(sample.yaw - target_state(6))) > 0.45;
        shape_.conflicts = conflict ? shape_.conflicts + 1 : 0;
        hold_update_ = conflict;
        recover = rejected || shape_.conflicts >= 2;
        if (!conflict && pair_offset >= 0) {
            shape_.mean_height = height;
            shape_.last_time = time;
        }
    } else if (pair_offset >= 0) {
        const Eigen::Vector3d dimensions = pair_offset % 2 == 0
            ? Eigen::Vector3d(ra, rb, dz) : Eigen::Vector3d(rb, ra, -dz);
        learn_shape(dimensions, height, time);
    } else {
        shape_ = {};
    }
    geometry_history_.push_back(sample);
    while (geometry_history_.size() > 16
           || (geometry_history_.size() > 3 && time - geometry_history_.front().time > 0.04)) {
        geometry_history_.pop_front();
    }
    if (!recover || geometry_history_.size() < 3 || time - geometry_history_.front().time < 0.012) {
        return false;
    }

    // 对解缠后的整车 yaw 和车心做短窗直线拟合，避免直接沿用失配的预测速度。
    double mean_time = 0.0;
    for (const auto& point: geometry_history_) {
        mean_time += point.time - time;
    }
    mean_time /= static_cast<double>(geometry_history_.size());
    Eigen::Vector3d slope = Eigen::Vector3d::Zero();
    double denominator = 0.0;
    for (const auto& point: geometry_history_) {
        const double t = point.time - time - mean_time;
        denominator += t * t;
        slope += t * Eigen::Vector3d(
            point.center.x() - sample.center.x(), point.center.y() - sample.center.y(),
            point.yaw - sample.yaw
        );
    }
    slope /= denominator;
    if (!slope.allFinite() || slope.head<2>().norm() > MAX_SPEED || std::abs(slope.z()) > MAX_SPIN) {
        return false;
    }

    RobotStateEKF::MatrixX1 restored = target_state;
    restored.head<8>() << sample.center.x(), slope.x(), sample.center.y(), slope.y(),
        sample.center.z(), 0.0, reduced_angle(sample.yaw), slope.z();
    // 运动状态初始方差按位置、速度、朝向和角速度的各自单位平方给出。
    Eigen::Matrix<double, 8, 1> variance;
    variance << 0.01, 4.0, 0.01, 4.0, 0.01, 1.0, 0.04, 25.0;
    if (!ekf->restore_motion(restored, variance)) {
        return invalidate();
    }
    target_state = restored;
    shape_.conflicts = 0;
    shape_.mean_height = height;
    shape_.last_time = time;
    const int index = plates[1]->area > plates[0]->area ? 1 : 0;
    tracked_armor = *plates[index];
    const auto& p = tracked_armor.pose.position;
    const double xy = std::hypot(p.x, p.y);
    measurement << std::atan2(p.y, p.x), std::atan2(p.z, xy), std::hypot(xy, p.z),
        (index == 0 ? a : b);
    choose_yaw_diff = 0.5 * std::abs(error);
    FYT_INFO(
        "armor_solver", "Dual armor recovery {}: center=({:.3f}, {:.3f}), yaw rate={:.3f}",
        tracked_id, restored(0), restored(2), restored(7)
    );
    return true;
}

void Tracker::initEKF(const Armor& a) noexcept {
    double xa = a.pose.position.x;
    double ya = a.pose.position.y;
    double za = a.pose.position.z;

    double yaw = orientationToYaw(a.pose.orientation);

    target_state = Eigen::VectorXd::Zero(X_N);
    double r = 0.26;
    double xc = xa + r * cos(yaw);
    double yc = ya + r * sin(yaw);
    double zc = za;

    // xc, v_xc, yc, v_yc, zc, v_zc, yaw, v_yaw, r, dr, dz1, dz2
    target_state << xc, 0, yc, 0, zc, 0, yaw, 0, r, 0, 0, 0;

    ekf->init(target_state);
}

/**
 * @brief 基于 EKF 状态量更新 dz_list 和 radius_list
 * 
 */
void Tracker::computeArmorParams() noexcept {
    int n = static_cast<int>(tracked_armors_num);
    dz_list_.resize(n);
    radius_list_.resize(n);
    for (int i = 0; i < n; ++i) {
        // NORMAL_4 对称半径、高度
        // 循环嵌套有点多了
        if (tracked_armors_num == ArmorsNum::NORMAL_4) {
            if (i == 1 || i == 3) {
                dz_list_[i] = target_state(4) + target_state(10);
                radius_list_[i] = target_state(8) + target_state(9);
            } else {
                dz_list_[i] = target_state(4);
                radius_list_[i] = target_state(8);
            }
        }

        if (tracked_armors_num == ArmorsNum::OUTPOST_3) {
            // 前哨战完全不等高
            if (i == 1) {
                dz_list_[i] = target_state(4) + target_state(10);
            } else if (i == 2) {
                dz_list_[i] = target_state(4) + target_state(11);
            } else {
                dz_list_[i] = target_state(4);
            }

            // 半径相等
            radius_list_[i] = target_state(8);
        }
    }
}

double Tracker::orientationToYaw(const geometry_msgs::msg::Quaternion& q) noexcept {
    tf2::Quaternion tf_q;
    tf2::fromMsg(q, tf_q);
    double roll, pitch, yaw;
    tf2::Matrix3x3(tf_q).getRPY(roll, pitch, yaw);
    yaw = reduced_angle(yaw);
    return yaw;
}

/**
 * @brief 更新跟踪器状态机
 * 
 * @param matched 时候匹配到装甲板
 */
void Tracker::updateTracker(bool matched) noexcept {
    if (tracker_state == TrackerState::DETECTING) {
        if (matched) {
            detect_count_++;
            if (detect_count_ > tracking_thres) {
                detect_count_ = 0;
                tracker_state = TrackerState::TRACKING;
                FYT_INFO("armor_solver", "Tracker state: TRACKING {}", tracked_id);
            }
        } else {
            detect_count_ = 0;
            tracker_state = TrackerState::LOST;
            FYT_INFO("armor_solver", "Tracker state: LOST {}", tracked_id);
        }
    } else if (tracker_state == TrackerState::TRACKING) {
        if (!matched) {
            tracker_state = TrackerState::TEMP_LOST;
            lost_count_++;
            FYT_INFO("armor_solver", "Tracker state: TEMP_LOST {}", tracked_id);
        }
    } else if (tracker_state == TrackerState::TEMP_LOST) {
        if (!matched) {
            lost_count_++;
            if (lost_count_ > lost_thres) {
                lost_count_ = 0;
                tracker_state = TrackerState::LOST;
                FYT_INFO("armor_solver", "Tracker state: LOST {}", tracked_id);
            }
        } else {
            tracker_state = TrackerState::TRACKING;
            lost_count_ = 0;
            FYT_INFO("armor_solver", "Tracker state: TRACKING {}", tracked_id);
        }
    }

    state_machine_.setTrackerState(tracker_state);
}

} // namespace qd::auto_aim

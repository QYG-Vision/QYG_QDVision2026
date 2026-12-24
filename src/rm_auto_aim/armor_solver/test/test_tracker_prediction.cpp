#include "armor_solver/armor_tracker.hpp"

#include <cmath>
#include <utility>

#include <gtest/gtest.h>

namespace qd::auto_aim {
namespace {

    class TrackerPredictionTest: public ::testing::Test {
    protected:
        /** @brief 构造带有已知速度的跟踪状态，测试不打开相机或串口。 */
        void SetUp() override {
            FYT_REGISTER_LOGGER("armor_solver", "/tmp/qd_tracker_prediction_test", INFO);
            tracker_ = std::make_unique<Tracker>(0.5, 0.7);
            tracker_->tracking_thres = 2;
            tracker_->lost_thres = 5;
            tracker_->ekf = std::make_unique<RobotStateEKF>(
                Predict { dt_ },
                Measure {},
                []() { return RobotStateEKF::MatrixXX::Identity() * 1e-4; },
                [this](const RobotStateEKF::MatrixZ1&) {
                    return RobotStateEKF::MatrixZZ::Identity() * tracker_->observation_r_scale;
                },
                RobotStateEKF::MatrixXX::Identity()
            );
            initial_frame_ = std::make_shared<Tracker::Armors>();
            Tracker::Armor armor;
            armor.number = "3";
            armor.type = "small";
            armor.pose.position.x = 2.0;
            armor.pose.position.z = 0.2;
            armor.pose.orientation.w = 1.0;
            armor.area = 100.0;
            initial_frame_->armors.push_back(armor);
            tracker_->init(initial_frame_);
            tracker_->tracker_state = TrackerState::TRACKING;
            tracker_->target_state(1) = 1.0;
            tracker_->target_state(3) = -0.5;
            tracker_->target_state(7) = 0.2;
            tracker_->ekf->setState(tracker_->target_state);
        }

        /**
         * @brief 构造停止旋转并持续横向平移的相邻双板帧。
         * @param tick 从 1 开始的 10 ms 帧序号。
         * @return 带图像时间戳的双板观测。
         */
        Tracker::Armors::SharedPtr moving_pair(int tick) {
            auto frame = std::make_shared<Tracker::Armors>();
            frame->header.stamp.nanosec = tick * 10000000;
            for (int slot = 0; slot < 2; ++slot) {
                auto armor = initial_frame_->armors.front();
                const double yaw = slot * M_PI / 2.0;
                armor.pose.position.x = 2.26 + tick * 0.01 - 0.26 * std::cos(yaw);
                armor.pose.position.y = -tick * 0.005 - 0.26 * std::sin(yaw);
                tf2::Quaternion orientation;
                orientation.setRPY(0.0, 0.0, yaw);
                armor.pose.orientation = tf2::toMsg(orientation);
                frame->armors.push_back(armor);
            }
            return frame;
        }

        /**
         * @brief 构造奇数板高 6 cm、半径大 3 cm 的双板帧，交替交换输入顺序。
         * @param tick 从 1 开始的 10 ms 帧序号。
         * @return 带有可辨识结构的观测。
         */
        Tracker::Armors::SharedPtr asymmetric_pair(int tick) {
            auto frame = moving_pair(tick);
            frame->armors.back().pose.position.z += 0.06;
            frame->armors.back().pose.position.y -= 0.03;
            if (tick % 2 == 0) {
                std::swap(frame->armors.front(), frame->armors.back());
            }
            return frame;
        }

        /** @brief 用六帧不同输入顺序的双板建立可信结构。 */
        void learn_asymmetric_pair() {
            tracker_->ekf->setPredictFunc(Predict { 0.01 });
            tracker_->target_state(7) = 0.0;
            tracker_->ekf->setState(tracker_->target_state);
            for (int tick = 1; tick <= 6; ++tick) {
                tracker_->update(asymmetric_pair(tick));
            }
            EXPECT_NEAR(tracker_->target_state(8), 0.26, 1e-8);
            EXPECT_NEAR(tracker_->target_state(9), 0.03, 1e-8);
            EXPECT_NEAR(tracker_->target_state(10), 0.06, 1e-8);
        }

        /** @brief 用两帧正常联合更新建立历史，再注入车心漂移和残余自转速度。 */
        void prepare_drift() {
            tracker_->ekf->setPredictFunc(Predict { 0.01 });
            tracker_->target_state(7) = 0.0;
            tracker_->ekf->setState(tracker_->target_state);
            tracker_->update(moving_pair(1));
            tracker_->update(moving_pair(2));
            tracker_->target_state(0) += 1.5;
            tracker_->target_state(7) = 10.0;
            tracker_->ekf->setState(tracker_->target_state);
        }

        const double dt_ { 0.05 };
        std::unique_ptr<Tracker> tracker_;
        Tracker::Armors::SharedPtr initial_frame_;
    };

    TEST_F(TrackerPredictionTest, single_armor_noise_reduces_state_correction) {
        tracker_->collect_ekf_update_debug = true;
        tracker_->single_armor_r_scale = 1.0;
        tracker_->update(initial_frame_);
        ASSERT_EQ(tracker_->ekf_update_debug_records.size(), 1U);
        const auto baseline = tracker_->ekf_update_debug_records.front();
        const double baseline_correction = (baseline.posterior_state - baseline.prior_state).norm();
        ASSERT_GT(baseline_correction, 0.0);

        SetUp();
        tracker_->collect_ekf_update_debug = true;
        tracker_->single_armor_r_scale = 4.0;
        tracker_->update(initial_frame_);
        ASSERT_EQ(tracker_->ekf_update_debug_records.size(), 1U);
        const auto& reduced = tracker_->ekf_update_debug_records.front();
        EXPECT_LT((reduced.posterior_state - reduced.prior_state).norm(), baseline_correction);
        EXPECT_DOUBLE_EQ(tracker_->observation_r_scale, 4.0);
    }

    TEST_F(TrackerPredictionTest, restores_base_noise_after_single_armor_frame) {
        tracker_->update(initial_frame_);
        ASSERT_DOUBLE_EQ(tracker_->observation_r_scale, 4.0);
        auto two_armors = std::make_shared<Tracker::Armors>(*initial_frame_);
        two_armors->armors.push_back(two_armors->armors.front());
        tracker_->update(two_armors);
        EXPECT_DOUBLE_EQ(tracker_->observation_r_scale, 1.0);
        tracker_->update(std::make_shared<Tracker::Armors>());
        EXPECT_DOUBLE_EQ(tracker_->observation_r_scale, 1.0);
    }

    TEST_F(TrackerPredictionTest, predicts_vehicle_when_no_armor_is_detected) {
        const auto initial_target = tracker_->target_state;
        const auto initial_measurement = tracker_->measurement;

        tracker_->update(std::make_shared<Tracker::Armors>());

        EXPECT_NEAR(tracker_->target_state(0), initial_target(0) + dt_, 1e-10);
        EXPECT_NEAR(tracker_->target_state(2), initial_target(2) - 0.5 * dt_, 1e-10);
        EXPECT_NEAR(tracker_->target_state(6), initial_target(6) + 0.2 * dt_, 1e-10);
        EXPECT_TRUE(tracker_->measurement.isApprox(initial_measurement));
        EXPECT_EQ(tracker_->tracker_state, TrackerState::TEMP_LOST);
    }

    TEST_F(TrackerPredictionTest, advances_state_across_consecutive_missing_frames) {
        const auto initial_target = tracker_->target_state;
        auto missing_frame = std::make_shared<Tracker::Armors>();

        for (int i = 0; i < 3; ++i) {
            tracker_->update(missing_frame);
        }

        EXPECT_NEAR(tracker_->target_state(0), initial_target(0) + 3.0 * dt_, 1e-10);
        EXPECT_EQ(tracker_->tracker_state, TrackerState::TEMP_LOST);
    }

    TEST_F(TrackerPredictionTest, predicts_target_state_when_only_other_ids_are_visible) {
        const auto initial_target = tracker_->target_state;
        initial_frame_->armors.front().number = "4";

        tracker_->update(initial_frame_);

        EXPECT_NEAR(tracker_->target_state(0), initial_target(0) + dt_, 1e-10);
        EXPECT_NEAR(tracker_->target_state(2), initial_target(2) - 0.5 * dt_, 1e-10);
        EXPECT_EQ(tracker_->tracked_id, "3");
        EXPECT_EQ(tracker_->tracker_state, TrackerState::TEMP_LOST);
    }

    TEST_F(TrackerPredictionTest, preserves_existing_loss_timeout) {
        auto missing_frame = std::make_shared<Tracker::Armors>();
        for (int i = 0; i < tracker_->lost_thres; ++i) {
            tracker_->update(missing_frame);
            EXPECT_EQ(tracker_->tracker_state, TrackerState::TEMP_LOST);
        }
        tracker_->update(missing_frame);
        EXPECT_EQ(tracker_->tracker_state, TrackerState::LOST);
    }

    TEST_F(TrackerPredictionTest, preserves_ekf_rotation_when_matching_a_rotating_armor) {
        const double expected_yaw = tracker_->target_state(6) + 0.2 * dt_;
        const double expected_x = tracker_->target_state(0) + dt_;
        const double expected_y = tracker_->target_state(2) - 0.5 * dt_;
        const double radius = tracker_->target_state(8);
        auto& armor = initial_frame_->armors.front();
        armor.pose.position.x = expected_x - radius * std::cos(expected_yaw);
        armor.pose.position.y = expected_y - radius * std::sin(expected_yaw);
        tf2::Quaternion orientation;
        orientation.setRPY(0.0, 0.0, expected_yaw);
        armor.pose.orientation = tf2::toMsg(orientation);

        tracker_->update(initial_frame_);

        EXPECT_NEAR(tracker_->target_state(6), expected_yaw, 1e-10);
        EXPECT_NEAR(tracker_->target_state(7), 0.2, 1e-10);
        EXPECT_EQ(tracker_->tracker_state, TrackerState::TRACKING);
    }

    TEST_F(TrackerPredictionTest, rejects_far_same_id_observation_in_vehicle_model) {
        const auto initial_target = tracker_->target_state;
        initial_frame_->armors.front().pose.position.x += 2.0;

        tracker_->update(initial_frame_);

        EXPECT_NEAR(tracker_->target_state(0), initial_target(0) + dt_, 1e-10);
        EXPECT_EQ(tracker_->tracker_state, TrackerState::TEMP_LOST);
    }

    TEST_F(TrackerPredictionTest, accepts_a_valid_adjacent_armor) {
        const double expected_yaw = tracker_->target_state(6) + 0.2 * dt_;
        const double adjacent_yaw = expected_yaw + M_PI / 2.0;
        auto& armor = initial_frame_->armors.front();
        armor.pose.position.x = tracker_->target_state(0) + dt_
            - tracker_->target_state(8) * std::cos(adjacent_yaw);
        armor.pose.position.y = tracker_->target_state(2) - 0.5 * dt_
            - tracker_->target_state(8) * std::sin(adjacent_yaw);
        tf2::Quaternion orientation;
        orientation.setRPY(0.0, 0.0, adjacent_yaw);
        armor.pose.orientation = tf2::toMsg(orientation);

        tracker_->update(initial_frame_);

        EXPECT_NEAR(tracker_->target_state(6), expected_yaw, 1e-10);
        EXPECT_EQ(tracker_->tracker_state, TrackerState::TRACKING);
    }

    TEST_F(TrackerPredictionTest, rejects_yaw_outside_every_candidate_gate) {
        const auto initial_target = tracker_->target_state;
        tf2::Quaternion orientation;
        orientation.setRPY(0.0, 0.0, M_PI / 4.0 + 0.2 * dt_);
        initial_frame_->armors.front().pose.orientation = tf2::toMsg(orientation);

        tracker_->update(initial_frame_);

        EXPECT_NEAR(tracker_->target_state(0), initial_target(0) + dt_, 1e-10);
        EXPECT_NEAR(tracker_->target_state(6), initial_target(6) + 0.2 * dt_, 1e-10);
        EXPECT_EQ(tracker_->tracker_state, TrackerState::TEMP_LOST);
    }

    TEST_F(TrackerPredictionTest, still_updates_a_stationary_matching_armor) {
        tracker_->target_state(1) = 0.0;
        tracker_->target_state(3) = 0.0;
        tracker_->target_state(7) = 0.0;
        tracker_->ekf->setState(tracker_->target_state);
        const auto initial_target = tracker_->target_state;

        tracker_->update(initial_frame_);

        EXPECT_TRUE(tracker_->target_state.isApprox(initial_target, 1e-10));
        EXPECT_EQ(tracker_->tracker_state, TrackerState::TRACKING);
    }

    TEST_F(TrackerPredictionTest, debug_measurement_matches_the_selected_largest_armor) {
        auto other_armor = initial_frame_->armors.front();
        other_armor.area = 50.0;
        other_armor.pose.position.y = -0.26;
        other_armor.pose.orientation.z = std::sin(M_PI / 4.0);
        other_armor.pose.orientation.w = std::cos(M_PI / 4.0);
        initial_frame_->armors.push_back(other_armor);

        tracker_->update(initial_frame_);

        ASSERT_TRUE(tracker_->has_measurement());
        const auto& position = tracker_->tracked_armor.pose.position;
        EXPECT_DOUBLE_EQ(tracker_->tracked_armor.area, 100.0);
        EXPECT_NEAR(tracker_->measurement(0), std::atan2(position.y, position.x), 1e-10);
        EXPECT_NEAR(
            tracker_->measurement(2),
            std::sqrt(position.x * position.x + position.y * position.y + position.z * position.z),
            1e-10
        );
        EXPECT_NEAR(tracker_->measurement(3), 0.0, 1e-10);

        tracker_->update(std::make_shared<Tracker::Armors>());
        EXPECT_FALSE(tracker_->has_measurement());
    }

    TEST_F(TrackerPredictionTest, refreshes_drift_inside_normal_association_gate) {
        learn_asymmetric_pair();
        tracker_->target_state(0) += 0.20;
        tracker_->target_state(4) += 0.06;
        tracker_->ekf->setState(tracker_->target_state);
        tracker_->collect_ekf_update_debug = true;
        tracker_->update(asymmetric_pair(7));
        EXPECT_TRUE(tracker_->ekf_update_debug_records.empty());
        EXPECT_EQ(tracker_->tracker_state, TrackerState::TRACKING);
        tracker_->update(asymmetric_pair(8));
        EXPECT_TRUE(tracker_->geometry_recovered);
        EXPECT_NEAR(tracker_->target_state(0), 2.34, 1e-8);
        EXPECT_NEAR(tracker_->target_state(4), 0.20, 1e-8);
        EXPECT_NEAR(tracker_->target_state(10), 0.06, 1e-8);
    }

    TEST_F(TrackerPredictionTest, corrects_swapped_groups_without_waiting_for_lost) {
        learn_asymmetric_pair();
        tracker_->target_state(6) = M_PI / 2.0;
        tracker_->ekf->setState(tracker_->target_state);
        tracker_->update(asymmetric_pair(7));
        tracker_->update(asymmetric_pair(8));
        EXPECT_TRUE(tracker_->geometry_recovered);
        EXPECT_NEAR(tracker_->target_state(6), 0.0, 1e-8);
        EXPECT_EQ(tracker_->tracker_state, TrackerState::TRACKING);
    }

    TEST_F(TrackerPredictionTest, rejects_wrong_height_on_single_and_fallback) {
        learn_asymmetric_pair();
        tracker_->collect_ekf_update_debug = true;
        auto frame = asymmetric_pair(7);
        frame->armors.resize(1);
        frame->armors.front().pose.position.z += 0.06;
        tracker_->update(frame);
        EXPECT_TRUE(tracker_->ekf_update_debug_records.empty());
        frame->header.stamp.nanosec += 10000000;
        const auto duplicate = frame->armors.front();
        frame->armors.push_back(duplicate);
        tracker_->update(frame);
        EXPECT_TRUE(tracker_->ekf_update_debug_records.empty());
        EXPECT_NEAR(tracker_->target_state(10), 0.06, 1e-8);
    }

    TEST_F(TrackerPredictionTest, retains_shape_but_rebuilds_motion_after_gap) {
        learn_asymmetric_pair();
        tracker_->target_state(0) += 1.5;
        tracker_->target_state(10) = -0.06;
        tracker_->ekf->setState(tracker_->target_state);
        tracker_->update(asymmetric_pair(20));
        EXPECT_FALSE(tracker_->geometry_recovered);
        EXPECT_NEAR(tracker_->target_state(10), 0.06, 1e-8);
        tracker_->update(asymmetric_pair(21));
        tracker_->update(asymmetric_pair(22));
        EXPECT_TRUE(tracker_->geometry_recovered);
        EXPECT_NEAR(tracker_->target_state(1), 1.0, 1e-8);
        EXPECT_EQ(tracker_->tracker_state, TrackerState::TRACKING);
    }

    TEST_F(TrackerPredictionTest, geometry_recovers_motion_after_both_slots_fail) {
        prepare_drift();
        const Eigen::Vector4d structure = tracker_->target_state.tail<4>();
        tracker_->collect_ekf_update_debug = true;
        auto frame = moving_pair(3);
        std::swap(frame->armors.front(), frame->armors.back());
        tracker_->update(frame);
        ASSERT_TRUE(tracker_->geometry_recovered);
        EXPECT_TRUE(tracker_->ekf_update_debug_records.empty());
        EXPECT_EQ(tracker_->tracker_state, TrackerState::TRACKING);
        EXPECT_NEAR(tracker_->target_state(0), 2.29, 1e-8);
        EXPECT_NEAR(tracker_->target_state(1), 1.0, 1e-8);
        EXPECT_NEAR(tracker_->target_state(2), -0.015, 1e-8);
        EXPECT_NEAR(tracker_->target_state(3), -0.5, 1e-8);
        EXPECT_NEAR(tracker_->target_state(7), 0.0, 1e-8);
        EXPECT_TRUE(structure.isApprox(tracker_->target_state.tail<4>()));
        tracker_->update(moving_pair(4));
        EXPECT_FALSE(tracker_->geometry_recovered);
        EXPECT_EQ(tracker_->ekf_update_debug_records.size(), 2U);
        EXPECT_TRUE(tracker_->target_state.allFinite());
    }

    TEST_F(TrackerPredictionTest, inconsistent_centers_do_not_reset_motion) {
        prepare_drift();
        auto frame = moving_pair(3);
        frame->armors.back().pose.position.y += 0.3;
        tracker_->update(frame);
        EXPECT_FALSE(tracker_->geometry_recovered);
        EXPECT_EQ(tracker_->tracker_state, TrackerState::TEMP_LOST);
    }

    TEST_F(TrackerPredictionTest, repeated_stamp_invalidates_geometry_history) {
        prepare_drift();
        tracker_->update(moving_pair(2));
        EXPECT_FALSE(tracker_->geometry_recovered);
        EXPECT_EQ(tracker_->tracker_state, TrackerState::TEMP_LOST);
    }

    TEST_F(TrackerPredictionTest, duplicate_observations_use_only_one_slot) {
        tracker_->collect_ekf_update_debug = true;
        auto frame = std::make_shared<Tracker::Armors>(*initial_frame_);
        frame->armors.push_back(initial_frame_->armors.front());
        tracker_->update(frame);
        ASSERT_EQ(tracker_->ekf_update_debug_records.size(), 1U);
        EXPECT_EQ(tracker_->ekf_update_debug_records.front().accepted_update_count, 1);
    }

    TEST_F(TrackerPredictionTest, stopped_rotation_with_translation_is_order_independent) {
        auto frame = std::make_shared<Tracker::Armors>();
        for (int slot = 0; slot < 2; ++slot) {
            auto armor = initial_frame_->armors.front();
            const double yaw = tracker_->target_state(6) + slot * M_PI / 2.0;
            const double radius = tracker_->target_state(8) + slot * tracker_->target_state(9);
            armor.pose.position.x = tracker_->target_state(0) + dt_ - radius * std::cos(yaw);
            armor.pose.position.y = tracker_->target_state(2) - 0.5 * dt_ - radius * std::sin(yaw);
            tf2::Quaternion orientation;
            orientation.setRPY(0.0, 0.0, yaw);
            armor.pose.orientation = tf2::toMsg(orientation);
            frame->armors.push_back(armor);
        }
        auto run = [&]() {
            tracker_->collect_ekf_update_debug = true;
            tracker_->target_state(7) = 8.0;
            tracker_->ekf->setState(tracker_->target_state);
            tracker_->update(frame);
            return tracker_->target_state;
        };
        const auto forward = run();
        ASSERT_EQ(tracker_->ekf_update_debug_records.size(), 2U);
        const auto& a = tracker_->ekf_update_debug_records.front();
        const auto& b = tracker_->ekf_update_debug_records.back();
        EXPECT_TRUE(a.prior_state.isApprox(b.prior_state));
        EXPECT_TRUE(a.posterior_state.isApprox(b.posterior_state));
        EXPECT_DOUBLE_EQ(a.nis, b.nis);
        EXPECT_GT(a.nis, 0.0);
        EXPECT_LT(forward(7), 8.0);
        SetUp();
        std::swap(frame->armors.front(), frame->armors.back());
        EXPECT_TRUE(forward.isApprox(run(), 1e-10));
    }

    TEST_F(TrackerPredictionTest, records_both_observations_of_joint_update) {
        tracker_->collect_ekf_update_debug = true;
        auto double_armor_frame = std::make_shared<Tracker::Armors>();
        const double predicted_x = tracker_->target_state(0) + tracker_->target_state(1) * dt_;
        const double predicted_y = tracker_->target_state(2) + tracker_->target_state(3) * dt_;
        const double predicted_yaw =
            tracker_->target_state(6) + tracker_->target_state(7) * dt_;
        const double radius = tracker_->target_state(8);

        for (int offset = 0; offset < 2; ++offset) {
            Tracker::Armor armor = initial_frame_->armors.front();
            const double armor_yaw = predicted_yaw + offset * M_PI / 2.0;
            armor.pose.position.x = predicted_x - radius * std::cos(armor_yaw);
            armor.pose.position.y = predicted_y - radius * std::sin(armor_yaw);
            tf2::Quaternion orientation;
            orientation.setRPY(0.0, 0.0, armor_yaw);
            armor.pose.orientation = tf2::toMsg(orientation);
            double_armor_frame->armors.emplace_back(std::move(armor));
        }

        const std::vector<double> raw_pnp_yaws { predicted_yaw + 0.1,
                                                 predicted_yaw + M_PI / 2.0 - 0.1 };
        tracker_->update(double_armor_frame, raw_pnp_yaws);

        ASSERT_EQ(tracker_->ekf_update_debug_records.size(), 2U);
        const auto& first = tracker_->ekf_update_debug_records[0];
        const auto& second = tracker_->ekf_update_debug_records[1];
        EXPECT_EQ(first.frame_board_count, 2);
        EXPECT_EQ(first.accepted_update_count, 2);
        EXPECT_EQ(first.update_index, 0);
        EXPECT_EQ(first.armor_index, 0);
        EXPECT_EQ(first.best_offset, 0);
        EXPECT_NEAR(first.raw_pnp_yaw, raw_pnp_yaws[0], 1e-10);
        EXPECT_NEAR(first.measurement_yaw, predicted_yaw, 1e-10);
        EXPECT_EQ(second.update_index, 1);
        EXPECT_EQ(second.armor_index, 1);
        EXPECT_EQ(second.best_offset, 1);
        EXPECT_NEAR(second.raw_pnp_yaw, raw_pnp_yaws[1], 1e-10);
        EXPECT_NEAR(second.measurement_yaw, predicted_yaw + M_PI / 2.0, 1e-10);
        EXPECT_TRUE(first.prior_state.isApprox(second.prior_state, 1e-10));
        EXPECT_TRUE(first.posterior_state.isApprox(second.posterior_state, 1e-10));
        EXPECT_TRUE(first.innovation.isZero(1e-10));
        EXPECT_TRUE(second.innovation.isZero(1e-10));
    }

} // namespace
} // namespace qd::auto_aim

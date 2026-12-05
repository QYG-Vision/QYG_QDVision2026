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
            tracker_->ekf_point = std::make_unique<ArmorStateEKF>(
                EkfPredict { dt_ },
                EkfMeasure {},
                []() { return ArmorStateEKF::MatrixXX::Identity() * 1e-4; },
                [](const ArmorStateEKF::MatrixZ1&) { return ArmorStateEKF::MatrixZZ::Identity(); },
                ArmorStateEKF::MatrixXX::Identity()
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
            tracker_->armor_state(1) = 1.0;
            tracker_->armor_state(3) = -0.5;
            tracker_->ekf->setState(tracker_->target_state);
            tracker_->ekf_point->setState(tracker_->armor_state);
        }

        const double dt_ { 0.05 };
        std::unique_ptr<Tracker> tracker_;
        Tracker::Armors::SharedPtr initial_frame_;
    };

    TEST_F(TrackerPredictionTest, single_armor_noise_reduces_only_robot_state_correction) {
        Eigen::VectorXd predicted_target = tracker_->target_state;
        predicted_target(0) += predicted_target(1) * dt_;
        predicted_target(2) += predicted_target(3) * dt_;
        predicted_target(6) += predicted_target(7) * dt_;

        tracker_->single_armor_r_scale = 1.0;
        tracker_->update(initial_frame_);
        const double baseline_correction = (tracker_->target_state - predicted_target).norm();
        const Eigen::VectorXd baseline_armor_state = tracker_->armor_state;
        ASSERT_GT(baseline_correction, 0.0);
        ASSERT_TRUE(tracker_->has_measurement());

        SetUp();
        tracker_->single_armor_r_scale = 100.0;
        tracker_->update(initial_frame_);

        EXPECT_LT((tracker_->target_state - predicted_target).norm(), baseline_correction);
        EXPECT_TRUE(tracker_->armor_state.isApprox(baseline_armor_state, 1e-10));
        EXPECT_DOUBLE_EQ(tracker_->observation_r_scale, 100.0);
        EXPECT_TRUE(tracker_->has_measurement());
    }

    TEST_F(TrackerPredictionTest, counts_only_tracked_id_and_restores_base_noise) {
        tracker_->single_armor_r_scale = 100.0;
        auto mixed_frame = std::make_shared<Tracker::Armors>(*initial_frame_);
        auto other_armor = initial_frame_->armors.front();
        other_armor.number = "4";
        mixed_frame->armors.push_back(other_armor);
        tracker_->update(mixed_frame);
        EXPECT_DOUBLE_EQ(tracker_->observation_r_scale, 100.0);

        auto two_armors = std::make_shared<Tracker::Armors>(*initial_frame_);
        two_armors->armors.push_back(two_armors->armors.front());
        tracker_->update(two_armors);
        EXPECT_DOUBLE_EQ(tracker_->observation_r_scale, 1.0);

        tracker_->update(initial_frame_);
        EXPECT_DOUBLE_EQ(tracker_->observation_r_scale, 100.0);
        tracker_->update(std::make_shared<Tracker::Armors>());
        EXPECT_DOUBLE_EQ(tracker_->observation_r_scale, 1.0);

        tracker_->update(initial_frame_);
        ASSERT_DOUBLE_EQ(tracker_->observation_r_scale, 100.0);
        auto other_id_frame = std::make_shared<Tracker::Armors>();
        other_id_frame->armors.push_back(other_armor);
        tracker_->update(other_id_frame);
        EXPECT_DOUBLE_EQ(tracker_->observation_r_scale, 1.0);
    }

    TEST_F(TrackerPredictionTest, predicts_both_models_when_no_armor_is_detected) {
        const auto initial_target = tracker_->target_state;
        const auto initial_armor = tracker_->armor_state;
        const auto initial_measurement = tracker_->measurement;

        tracker_->update(std::make_shared<Tracker::Armors>());

        EXPECT_NEAR(tracker_->target_state(0), initial_target(0) + dt_, 1e-10);
        EXPECT_NEAR(tracker_->target_state(2), initial_target(2) - 0.5 * dt_, 1e-10);
        EXPECT_NEAR(tracker_->target_state(6), initial_target(6) + 0.2 * dt_, 1e-10);
        EXPECT_NEAR(tracker_->armor_state(0), initial_armor(0) + dt_, 1e-10);
        EXPECT_NEAR(tracker_->armor_state(2), initial_armor(2) - 0.5 * dt_, 1e-10);
        EXPECT_TRUE(tracker_->measurement.isApprox(initial_measurement));
        EXPECT_FALSE(tracker_->has_measurement());
        EXPECT_EQ(tracker_->tracker_state, TrackerState::TEMP_LOST);
    }

    TEST_F(TrackerPredictionTest, advances_state_across_consecutive_missing_frames) {
        const auto initial_target = tracker_->target_state;
        const auto initial_armor = tracker_->armor_state;
        auto missing_frame = std::make_shared<Tracker::Armors>();

        for (int i = 0; i < 3; ++i) {
            tracker_->update(missing_frame);
        }

        EXPECT_NEAR(tracker_->target_state(0), initial_target(0) + 3.0 * dt_, 1e-10);
        EXPECT_NEAR(tracker_->target_state(6), initial_target(6) + 3.0 * 0.2 * dt_, 1e-10);
        EXPECT_NEAR(tracker_->target_state(7), 0.2, 1e-10);
        EXPECT_NEAR(tracker_->armor_state(0), initial_armor(0) + 3.0 * dt_, 1e-10);
        EXPECT_EQ(tracker_->tracker_state, TrackerState::TEMP_LOST);
    }

    TEST_F(TrackerPredictionTest, predicts_armor_state_when_only_other_ids_are_visible) {
        const auto initial_armor = tracker_->armor_state;
        initial_frame_->armors.front().number = "4";

        tracker_->update(initial_frame_);

        EXPECT_NEAR(tracker_->armor_state(0), initial_armor(0) + dt_, 1e-10);
        EXPECT_NEAR(tracker_->armor_state(2), initial_armor(2) - 0.5 * dt_, 1e-10);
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

    TEST_F(TrackerPredictionTest, rejects_far_same_id_observation_in_both_models) {
        const auto initial_target = tracker_->target_state;
        const auto initial_armor = tracker_->armor_state;
        initial_frame_->armors.front().pose.position.x += 2.0;

        tracker_->update(initial_frame_);

        EXPECT_NEAR(tracker_->target_state(0), initial_target(0) + dt_, 1e-10);
        EXPECT_NEAR(tracker_->armor_state(0), initial_armor(0) + dt_, 1e-10);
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
        tracker_->armor_state(1) = 0.0;
        tracker_->armor_state(3) = 0.0;
        tracker_->ekf->setState(tracker_->target_state);
        tracker_->ekf_point->setState(tracker_->armor_state);
        const auto initial_target = tracker_->target_state;
        const auto initial_armor = tracker_->armor_state;

        tracker_->update(initial_frame_);

        EXPECT_TRUE(tracker_->target_state.isApprox(initial_target, 1e-10));
        EXPECT_TRUE(tracker_->armor_state.isApprox(initial_armor, 1e-10));
        EXPECT_TRUE(tracker_->has_measurement());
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

    TEST_F(TrackerPredictionTest, corrects_rotation_from_a_matching_armor) {
        const double observed_yaw = 0.1;
        const double predicted_yaw = tracker_->target_state(6) + tracker_->target_state(7) * dt_;
        auto& armor = initial_frame_->armors.front();
        armor.pose.orientation.z = std::sin(observed_yaw / 2.0);
        armor.pose.orientation.w = std::cos(observed_yaw / 2.0);
        armor.pose.position.x = tracker_->target_state(0) + tracker_->target_state(1) * dt_
            - tracker_->target_state(8) * std::cos(observed_yaw);
        armor.pose.position.y = tracker_->target_state(2) + tracker_->target_state(3) * dt_
            - tracker_->target_state(8) * std::sin(observed_yaw);

        tracker_->update(initial_frame_);

        EXPECT_TRUE(tracker_->target_state.allFinite());
        EXPECT_GT(tracker_->target_state(6), predicted_yaw);
        EXPECT_LT(tracker_->target_state(6), observed_yaw);
        EXPECT_GT(tracker_->target_state(7), 0.2);
        EXPECT_EQ(tracker_->tracker_state, TrackerState::TRACKING);

        const double corrected_yaw = tracker_->target_state(6);
        const double corrected_velocity = tracker_->target_state(7);
        tracker_->update(std::make_shared<Tracker::Armors>());

        EXPECT_NEAR(tracker_->target_state(6), corrected_yaw + corrected_velocity * dt_, 1e-10);
        EXPECT_NEAR(tracker_->target_state(7), corrected_velocity, 1e-10);
    }

    TEST_F(TrackerPredictionTest, preserves_outpost_constraints_and_subsequent_prediction) {
        initial_frame_->armors.front().number = "outpost";
        for (const double direction: { -1.0, 1.0 }) {
            tracker_->init(initial_frame_);
            tracker_->tracker_state = TrackerState::TRACKING;
            // 使预测 yaw 与观测一致，单独检查前哨站角速度和半径约束。
            tracker_->target_state(7) = direction * 3.0;
            tracker_->target_state(6) = -tracker_->target_state(7) * dt_;
            tracker_->ekf->setState(tracker_->target_state);

            tracker_->update(initial_frame_);

            EXPECT_EQ(tracker_->tracked_armors_num, ArmorsNum::OUTPOST_3);
            EXPECT_NEAR(tracker_->target_state(7), direction * OUTPOST_SPEED, 1e-10);
            EXPECT_DOUBLE_EQ(tracker_->target_state(8), OUTPOST_RADIUS);
            EXPECT_DOUBLE_EQ(tracker_->target_state(9), 0.0);
            EXPECT_EQ(tracker_->tracker_state, TrackerState::TRACKING);
            for (const double radius: tracker_->radius_list_) {
                EXPECT_DOUBLE_EQ(radius, OUTPOST_RADIUS);
            }

            const double corrected_yaw = tracker_->target_state(6);
            tracker_->update(std::make_shared<Tracker::Armors>());

            EXPECT_NEAR(
                tracker_->target_state(6), corrected_yaw + direction * OUTPOST_SPEED * dt_, 1e-10
            );
            EXPECT_NEAR(tracker_->target_state(7), direction * OUTPOST_SPEED, 1e-10);
        }
    }

    TEST_F(TrackerPredictionTest, records_each_accepted_ekf_update_in_order) {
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
        EXPECT_NEAR(first.optimized_yaw, predicted_yaw, 1e-10);
        EXPECT_EQ(second.update_index, 1);
        EXPECT_EQ(second.armor_index, 1);
        EXPECT_EQ(second.best_offset, 1);
        EXPECT_NEAR(second.raw_pnp_yaw, raw_pnp_yaws[1], 1e-10);
        EXPECT_NEAR(second.optimized_yaw, predicted_yaw + M_PI / 2.0, 1e-10);
        EXPECT_TRUE(first.posterior_state.isApprox(second.prior_state, 1e-10));
        EXPECT_TRUE(first.innovation.isZero(1e-10));
        EXPECT_TRUE(second.innovation.isZero(1e-10));

        tracker_->update(std::make_shared<Tracker::Armors>());
        EXPECT_TRUE(tracker_->ekf_update_debug_records.empty());
        EXPECT_FALSE(tracker_->has_measurement());
    }

    TEST_F(TrackerPredictionTest, disabling_debug_preserves_filter_updates) {
        tracker_->update(initial_frame_);
        const Eigen::VectorXd baseline_target = tracker_->target_state;
        const Eigen::VectorXd baseline_armor = tracker_->armor_state;
        EXPECT_TRUE(tracker_->ekf_update_debug_records.empty());

        SetUp();
        tracker_->collect_ekf_update_debug = true;
        tracker_->update(initial_frame_);
        ASSERT_EQ(tracker_->ekf_update_debug_records.size(), 1U);
        EXPECT_TRUE(tracker_->target_state.isApprox(baseline_target, 1e-10));
        EXPECT_TRUE(tracker_->armor_state.isApprox(baseline_armor, 1e-10));
    }

    TEST_F(TrackerPredictionTest, reset_requires_fresh_consecutive_detections) {
        tracker_->reset();
        EXPECT_EQ(tracker_->tracker_state, TrackerState::LOST);
        EXPECT_TRUE(tracker_->tracked_id.empty());
        tracker_->init(initial_frame_);
        for (int i = 0; i < tracker_->tracking_thres; ++i) {
            tracker_->update(initial_frame_);
        }
        ASSERT_EQ(tracker_->tracker_state, TrackerState::DETECTING);

        // 中断前已经积累的连续检测次数不能用于中断后的确认。
        tracker_->reset();
        tracker_->init(initial_frame_);
        for (int i = 0; i < tracker_->tracking_thres; ++i) {
            tracker_->update(initial_frame_);
            EXPECT_EQ(tracker_->tracker_state, TrackerState::DETECTING);
        }
        tracker_->update(initial_frame_);
        EXPECT_EQ(tracker_->tracker_state, TrackerState::TRACKING);
    }

    TEST_F(TrackerPredictionTest, reset_clears_measurement_and_debug_state) {
        tracker_->collect_ekf_update_debug = true;
        tracker_->single_armor_r_scale = 100.0;
        tracker_->update(initial_frame_);
        ASSERT_TRUE(tracker_->has_measurement());
        ASSERT_EQ(tracker_->ekf_update_debug_records.size(), 1U);
        ASSERT_DOUBLE_EQ(tracker_->observation_r_scale, 100.0);

        tracker_->reset();

        EXPECT_FALSE(tracker_->has_measurement());
        EXPECT_TRUE(tracker_->ekf_update_debug_records.empty());
        EXPECT_DOUBLE_EQ(tracker_->observation_r_scale, 1.0);
        EXPECT_EQ(tracker_->tracker_state, TrackerState::LOST);
        EXPECT_TRUE(tracker_->tracked_id.empty());
    }

    TEST_F(TrackerPredictionTest, reset_discards_previous_missing_frame_count) {
        const auto missing = std::make_shared<Tracker::Armors>();
        for (int i = 0; i < 3; ++i) {
            tracker_->update(missing);
        }
        ASSERT_EQ(tracker_->tracker_state, TrackerState::TEMP_LOST);
        tracker_->reset();
        tracker_->init(initial_frame_);
        for (int i = 0; i <= tracker_->tracking_thres; ++i) {
            tracker_->update(initial_frame_);
        }
        ASSERT_EQ(tracker_->tracker_state, TrackerState::TRACKING);
        for (int i = 0; i < tracker_->lost_thres; ++i) {
            tracker_->update(missing);
            EXPECT_EQ(tracker_->tracker_state, TrackerState::TEMP_LOST);
        }
        tracker_->update(missing);
        EXPECT_EQ(tracker_->tracker_state, TrackerState::LOST);
    }

} // namespace
} // namespace qd::auto_aim

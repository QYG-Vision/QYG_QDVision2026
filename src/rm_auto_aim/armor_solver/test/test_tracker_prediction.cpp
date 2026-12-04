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
        EXPECT_EQ(tracker_->tracker_state, TrackerState::TRACKING);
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
    }

} // namespace
} // namespace qd::auto_aim

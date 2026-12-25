#include "armor_solver/armor_tracker.hpp"

#include <gtest/gtest.h>

namespace qd::auto_aim {
namespace {

    class TrackerPredictionTest: public ::testing::Test {
    protected:
        /** @brief 构造带有已知速度的跟踪状态，测试不打开相机或串口。 */
        void SetUp() override {
            FYT_REGISTER_LOGGER("armor_solver", "/tmp/qd_tracker_prediction_test", INFO);
            tracker_ = std::make_unique<Tracker>(0.5, 0.7);
            tracker_->confirmation_frames = 4;
            tracker_->lost_thres = 5;
            tracker_->ekf = std::make_unique<RobotStateEKF>(
                Predict { dt_ },
                Measure {},
                []() { return RobotStateEKF::MatrixXX::Identity() * 1e-4; },
                [](const RobotStateEKF::MatrixZ1&) { return RobotStateEKF::MatrixZZ::Identity(); },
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
        EXPECT_EQ(tracker_->events, Tracker::TrackingDebug::TEMP_LOST);
    }

    TEST_F(TrackerPredictionTest, switch_snapshot_preserves_prediction_and_same_frame_timestamp) {
        using Debug = Tracker::TrackingDebug;
        auto& near = initial_frame_->armors.front();
        near.area = 60;
        auto other = near;
        other.area = 100;
        other.pose.position.y = 0.35;
        initial_frame_->armors.push_back(other);
        initial_frame_->header.stamp.sec = 10;
        initial_frame_->header.stamp.nanosec = 1234;
        initial_frame_->header.frame_id = "odom";
        tracker_->update(initial_frame_);
        const auto msg = tracker_->trackingDebug(initial_frame_->header, 0);
        EXPECT_EQ(msg.header, initial_frame_->header);
        EXPECT_EQ(msg.events, Debug::ARMOR_SWITCH | Debug::RESET);
        EXPECT_EQ(msg.tracker_state, static_cast<uint8_t>(TrackerState::TRACKING));
        EXPECT_TRUE(msg.has_prediction);
        EXPECT_DOUBLE_EQ(msg.predicted_velocity.x, 1.0);
        EXPECT_DOUBLE_EQ(msg.predicted_velocity.y, -0.5);
        EXPECT_DOUBLE_EQ(msg.position.y, 0.35);
        EXPECT_DOUBLE_EQ(msg.velocity.y, 0.0);
        EXPECT_NEAR(msg.match_distance, std::hypot(dt_, 0.5 * dt_), 1e-10);
        EXPECT_GT(msg.covariance[0], 0.0);
        EXPECT_EQ(tracker_->trackingDebug(initial_frame_->header, 0).events, msg.events);
        tracker_->update(initial_frame_);
        EXPECT_EQ(tracker_->events, Debug::NORMAL);
    }

    TEST_F(TrackerPredictionTest, distance_reset_and_id_change_have_distinct_events) {
        using Debug = Tracker::TrackingDebug;
        initial_frame_->armors.front().pose.position.y = 1.0;
        tracker_->update(initial_frame_);
        EXPECT_EQ(tracker_->events, Debug::DISTANCE_RESET | Debug::RESET);
        initial_frame_->armors.front().number = "4";
        tracker_->init(initial_frame_);
        EXPECT_EQ(tracker_->events, Debug::TARGET_CHANGE | Debug::RESET);
        EXPECT_FALSE(tracker_->trackingDebug(initial_frame_->header, 0).has_prediction);
        EXPECT_TRUE(tracker_->stateIsFinite());
        tracker_->target_state(2) = std::numeric_limits<double>::quiet_NaN();
        EXPECT_FALSE(tracker_->stateIsFinite());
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

    TEST_F(TrackerPredictionTest, reset_requires_fresh_consecutive_detections) {
        tracker_->reset();
        EXPECT_EQ(tracker_->tracker_state, TrackerState::LOST);
        EXPECT_TRUE(tracker_->tracked_id.empty());
        tracker_->init(initial_frame_);
        for (int frame = 2; frame < tracker_->confirmation_frames; ++frame) {
            tracker_->update(initial_frame_);
        }
        ASSERT_EQ(tracker_->tracker_state, TrackerState::DETECTING);

        // 中断前已经积累的连续检测次数不能用于中断后的确认。
        tracker_->reset();
        tracker_->init(initial_frame_);
        for (int frame = 2; frame < tracker_->confirmation_frames; ++frame) {
            tracker_->update(initial_frame_);
            EXPECT_EQ(tracker_->tracker_state, TrackerState::DETECTING);
        }
        tracker_->update(initial_frame_);
        EXPECT_EQ(tracker_->tracker_state, TrackerState::TRACKING);
    }

    TEST_F(TrackerPredictionTest, lost_keeps_searching_and_requires_four_consecutive_frames) {
        const auto empty = std::make_shared<Tracker::Armors>();
        for (int i = 0; i <= tracker_->lost_thres; ++i) {
            tracker_->update(empty);
        }
        ASSERT_EQ(tracker_->tracker_state, TrackerState::LOST);
        for (int i = 0; i < 100; ++i) {
            tracker_->init(empty);
            ASSERT_EQ(tracker_->tracker_state, TrackerState::LOST);
        }

        // 第一次出现只持续三帧，随后空帧使确认中断。
        tracker_->init(initial_frame_);
        tracker_->update(initial_frame_);
        tracker_->update(initial_frame_);
        ASSERT_EQ(tracker_->tracker_state, TrackerState::DETECTING);
        tracker_->update(empty);
        ASSERT_EQ(tracker_->tracker_state, TrackerState::LOST);

        tracker_->init(initial_frame_);
        ASSERT_EQ(tracker_->tracker_state, TrackerState::DETECTING);
        for (int frame = 2; frame <= 3; ++frame) {
            tracker_->update(initial_frame_);
            ASSERT_EQ(tracker_->tracker_state, TrackerState::DETECTING);
        }
        tracker_->update(initial_frame_);
        EXPECT_EQ(tracker_->tracker_state, TrackerState::TRACKING);
    }

    TEST_F(TrackerPredictionTest, different_id_cannot_complete_confirmation) {
        tracker_->init(initial_frame_);
        tracker_->update(initial_frame_);
        tracker_->update(initial_frame_);
        initial_frame_->armors.front().number = "4";
        tracker_->update(initial_frame_);
        ASSERT_EQ(tracker_->tracker_state, TrackerState::LOST);
        tracker_->init(initial_frame_);
        ASSERT_EQ(tracker_->tracker_state, TrackerState::DETECTING);
        EXPECT_EQ(tracker_->tracked_id, "4");
    }

    TEST_F(TrackerPredictionTest, reinitialization_restarts_confirmation_even_after_a_gap) {
        tracker_->init(initial_frame_);
        tracker_->update(initial_frame_);
        tracker_->update(initial_frame_);
        ASSERT_EQ(tracker_->tracker_state, TrackerState::DETECTING);
        tracker_->init(initial_frame_);
        tracker_->update(initial_frame_);
        EXPECT_EQ(tracker_->tracker_state, TrackerState::DETECTING);

        tracker_->init(std::make_shared<Tracker::Armors>());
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
        for (int frame = 2; frame <= tracker_->confirmation_frames; ++frame) {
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

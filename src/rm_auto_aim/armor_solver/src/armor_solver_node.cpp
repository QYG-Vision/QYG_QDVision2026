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

#include "armor_solver/armor_solver_node.hpp"

#include <chrono>
#include <limits>
#include <stdexcept>

#include <cv_bridge/cv_bridge.h>
#include <image_transport/image_transport.hpp>
#include <sensor_msgs/image_encodings.hpp>

namespace qd::auto_aim {
namespace {
    cv::Scalar makeDrawColor(int blue, int green, int red, bool is_rgb) {
        if (is_rgb) {
            return cv::Scalar(red, green, blue);
        }
        return cv::Scalar(blue, green, red);
    }

    void getCameraParams(
        const sensor_msgs::msg::CameraInfo& camera_info,
        cv::Mat& camera_matrix,
        cv::Mat& distortion_coefficients
    ) {
        camera_matrix = cv::Mat(3, 3, CV_64F, const_cast<double*>(camera_info.k.data())).clone();

        if (camera_info.d.empty()) {
            distortion_coefficients = cv::Mat();
            return;
        }

        distortion_coefficients = cv::Mat(
                                      1,
                                      static_cast<int>(camera_info.d.size()),
                                      CV_64F,
                                      const_cast<double*>(camera_info.d.data())
        )
                                      .clone();
    }

    /**
     * @brief 提取目标坐标系姿态四元数中的 yaw。
     * @param orientation 目标坐标系下的装甲板姿态。
     * @return 归一化到常规欧拉角范围的 yaw，单位 rad。
     */
    double orientationToYaw(const geometry_msgs::msg::Quaternion& orientation) {
        tf2::Quaternion quaternion;
        tf2::fromMsg(orientation, quaternion);
        double roll = 0.0;
        double pitch = 0.0;
        double yaw = 0.0;
        tf2::Matrix3x3(quaternion).getRPY(roll, pitch, yaw);
        return yaw;
    }
} // namespace

ArmorSolverNode::ArmorSolverNode(const rclcpp::NodeOptions& options):
    Node("armor_solver", options),
    solver_(nullptr),
    solveYawPnP_(nullptr),
    state_machine_(qd::utils::VisionStateMachine::getInstance()) {
    // Register logger
    FYT_REGISTER_LOGGER("armor_solver", "qd2026-log", INFO);
    FYT_INFO("armor_solver", "Starting ArmorSolverNode!");

    init_accuracy_monitor();
    init_heat_monitor();

    // Tracker 初始化参数
    double max_match_distance = this->declare_parameter("tracker.max_match_distance", 0.2);
    double max_match_yaw_diff = this->declare_parameter("tracker.max_match_yaw_diff", 1.0);
    tracker_ = std::make_unique<Tracker>(max_match_distance, max_match_yaw_diff);
    tracker_->tracking_thres = this->declare_parameter("tracker.tracking_thres", 5);
    lost_time_thres_ = this->declare_parameter("tracker.lost_time_thres", 0.3);
    filter_reset_dt_thres_ = this->declare_parameter("tracker.filter_reset_dt_thres", 1.0);

    // tf2 relevant
    tf2_buffer_ = std::make_shared<tf2_ros::Buffer>(this->get_clock());
    // Create the timer interface before call to waitForTransform,
    // to avoid a tf2_ros::CreateTimerInterfaceException exception
    auto timer_interface = std::make_shared<tf2_ros::CreateTimerROS>(
        this->get_node_base_interface(),
        this->get_node_timers_interface()
    );
    tf2_buffer_->setCreateTimerInterface(timer_interface);
    tf2_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf2_buffer_);
    target_frame_ = this->declare_parameter("target_frame", "odom");
    gimble_frame_ = this->declare_parameter("gimble_frame", "gimbal_link");

    // Measurement publisher (for debug usage)
    measure_pub_ = this->create_publisher<rm_interfaces::msg::Measurement>(
        "armor_solver/measurement",
        rclcpp::SensorDataQoS()
    );
    ekf_update_debug_pub_ = this->create_publisher<rm_interfaces::msg::EkfUpdateDebug>(
        "armor_solver/ekf_update_debug",
        rclcpp::SensorDataQoS()
    );

    // Publisher
    armors_pub_ = this->create_publisher<rm_interfaces::msg::Armors>(
        "armor_solver/armors",
        rclcpp::SensorDataQoS()
    );
    target_pub_ = this->create_publisher<rm_interfaces::msg::Target>(
        "armor_solver/target",
        rclcpp::SensorDataQoS()
    );
    gimbal_pub_ = this->create_publisher<rm_interfaces::msg::GimbalCmd>(
        "armor_solver/cmd_gimbal",
        rclcpp::SensorDataQoS()
    );
    ballistic_debug_pub_ = this->create_publisher<rm_interfaces::msg::BallisticDebug>(
        "armor_solver/ballistic_debug",
        rclcpp::SensorDataQoS()
    );
    mpc_detail_pub_ = this->create_publisher<rm_interfaces::msg::MpcDebug>(
        "armor_solver/mpc_detail", rclcpp::SensorDataQoS());
    tracking_debug_pub_ = this->create_publisher<rm_interfaces::msg::TrackingDebug>(
        "armor_solver/tracking_debug", rclcpp::SensorDataQoS());
    tracking_rmse_pub_ = this->create_publisher<rm_interfaces::msg::TrackingRmse>(
        "armor_solver/tracking_rmse", rclcpp::SensorDataQoS());
    mpc_debug_pub_ = this->create_publisher<rm_interfaces::msg::MpcSummary>(
        "armor_solver/mpc_debug", rclcpp::SensorDataQoS());
    result_img_pub_ = image_transport::create_publisher(this, "armor_solver/result_img");
    result_image_publish_thread_ = std::thread(&ArmorSolverNode::resultImagePublishLoop, this);

    // Subscriber
    serial_receive_data_sub_ = this->create_subscription<rm_interfaces::msg::SerialReceiveData>(
        "serial/receive",
        rclcpp::SensorDataQoS(),
        std::bind(&ArmorSolverNode::serialCallback, this, std::placeholders::_1)
    );

    // Timer 250 Hz
    pub_timer_ = this->create_wall_timer(
        std::chrono::milliseconds(4),
        std::bind(&ArmorSolverNode::timerCallback, this)
    );
    armor_target_.header.frame_id = "";

    // Enable/Disable Armor Solver
    enable_ = true;
    set_mode_srv_ = this->create_service<rm_interfaces::srv::SetMode>(
        "armor_solver/set_mode",
        std::bind(
            &ArmorSolverNode::setModeCallback,
            this,
            std::placeholders::_1,
            std::placeholders::_2
        )
    );

    initMarkers();

    // Heartbeat
    heartbeat_ = HeartBeatPublisher::create(this);

    init_robot_ekf();

    enable_YawPnP = this->declare_parameter("enable_solveYawPnp", false);
    max_armor_distance_ = this->declare_parameter("max_armor_distance", 10.0);
    armor_frame_worker_thread_ = std::thread(&ArmorSolverNode::armorFrameWorkerLoop, this);
}

ArmorSolverNode::~ArmorSolverNode() {
    should_stop_armor_frame_worker_ = true;
    // 唤醒可能阻塞在 waitAndPopLatestArmorFrame 的工作线程，
    // 避免析构时多等一个 50ms 超时窗口。
    state_machine_.notifyArmorFrameWaiters();

    if (armor_frame_worker_thread_.joinable()) {
        armor_frame_worker_thread_.join();
    }

    should_stop_result_image_publish_ = true;
    result_image_cv_.notify_one();

    if (result_image_publish_thread_.joinable()) {
        result_image_publish_thread_.join();
    }
}

/**
 * @brief 定时回调，保证发给电控的消息连贯
 * 
 */
void ArmorSolverNode::timerCallback() {
    enable_ = state_machine_.shouldDetect();
    if (!enable_) {
        std::lock_guard<std::mutex> lock(solver_state_mutex_);
        reset_tracking_monitor();
        heat_manager_.reset_commands();
        return;
    }

    // Init message
    rm_interfaces::msg::GimbalCmd control_msg;
    control_msg.yaw_diff = 0;
    control_msg.pitch_diff = 0;
    control_msg.distance = -1;
    control_msg.pitch = 0;
    control_msg.yaw = 0;
    control_msg.fire_advice = false;
    control_msg.id = "0";
    control_msg.reference_status = "no_target";

    std::lock_guard<std::mutex> lock(solver_state_mutex_);
    if (solver_ == nullptr) {
        return;
    }

    // If target never detected
    if (armor_target_.header.frame_id.empty()) {
        reset_tracking_monitor();
        update_feed_rate(control_msg);
        gimbal_pub_->publish(std::make_unique<rm_interfaces::msg::GimbalCmd>(std::move(control_msg))
        );
        return;
    }

    if (armor_target_.tracking) {
        try {
            // 图像年龄沿用解算的 ROS 时间，跨节点耗时使用同机单调时钟。
            const auto solve_start_time = this->now();
            const auto solve_start = std::chrono::steady_clock::now();
            control_msg = solver_->solve(armor_target_, solve_start_time, tf2_buffer_);
            const auto solve_end = std::chrono::steady_clock::now();
            control_msg.image_stamp = armor_target_.header.stamp;
            control_msg.solve_start_stamp = solve_start_time;
            control_msg.solve_start_steady_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
                solve_start.time_since_epoch()).count();
            control_msg.solver_time_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
                solve_end - solve_start).count();
            FYT_DEBUG(
                "armor_solver",
                "Latency(img to predict): {:.2f} ms",
                (solve_start_time - armor_target_.header.stamp).seconds() * 1e3
            );
            FYT_DEBUG(
                "armor_solver",
                "Latency(armor solve): {:.2f} ms",
                control_msg.solver_time_ns * 1e-6
            );

            if (!control_msg.reference_valid) {
                control_msg.header.stamp = solve_start_time;
            }

            if (const auto debug = solver_->get_ballistic_debug()) {
                rm_interfaces::msg::BallisticDebug debug_msg;
                debug_msg.header = control_msg.header;
                debug_msg.geometric_pitch = debug->geometric_pitch_rad;
                debug_msg.compensated_pitch = debug->compensated_pitch_rad;
                debug_msg.delta_pitch =
                    debug_msg.compensated_pitch - debug_msg.geometric_pitch;
                debug_msg.ballistic_enabled = debug->ballistic_enabled;
                debug_msg.ballistic_success = debug->ballistic_success;
                ballistic_debug_pub_->publish(debug_msg);
            }

        } catch (...) {
            control_msg.reference_valid = false;
            control_msg.fire_advice = false;
            control_msg.reference_status = "solver_exception";
            FYT_ERROR("armor_solver", "Something went wrong in solver!");
        }
    }

    if (control_msg.reference_valid
        && (accuracy_active_ || tracking_debug_pub_->get_subscription_count() > 0
            || tracking_rmse_pub_->get_subscription_count() > 0))
    {
        const auto index = solver_->get_mpc_debug().selected_armor_index;
        if (!tracking_monitor_.record(control_msg, index)) {
            accuracy_manager_.reset();
            accuracy_status_ = "waiting_feedback";
        }
        publish_aligned_feedback();
    } else {
        reset_tracking_monitor();
    }

    if (mpc_debug_pub_->get_subscription_count() > 0) {
        rm_interfaces::msg::MpcSummary summary;
        const auto& detail = solver_->get_mpc_debug();
        summary.header = armor_target_.header;
        summary.header.stamp = detail.header.stamp;
        if (!armor_target_.tracking) summary.header.stamp = this->now();
        summary.target_id = armor_target_.id;
        summary.reference_valid = control_msg.reference_valid;
        summary.status = control_msg.reference_status;
        if (armor_target_.tracking) {
            summary.selected_armor_index = detail.selected_armor_index;
            summary.solve_time_ms = detail.yaw.solve_time_ms + detail.pitch.solve_time_ms;
        }
        const double missing = std::numeric_limits<double>::quiet_NaN();
        if (control_msg.reference_valid) {
            summary.plan_stamp = control_msg.header.stamp;
        }
        summary.reference_yaw = control_msg.reference_valid ? control_msg.exp_yaw : missing;
        summary.reference_pitch = control_msg.reference_valid ? control_msg.exp_pitch : missing;
        summary.planned_yaw = control_msg.reference_valid ? control_msg.yaw : missing;
        summary.planned_pitch = control_msg.reference_valid ? control_msg.pitch : missing;
        summary.yaw_plan_error = std::remainder(summary.reference_yaw - summary.planned_yaw, 2 * M_PI);
        summary.pitch_plan_error = summary.reference_pitch - summary.planned_pitch;
        mpc_debug_pub_->publish(summary);
    }

    if (mpc_detail_pub_->get_subscription_count() > 0) {
        auto debug = armor_target_.tracking ? solver_->get_mpc_debug()
                                           : rm_interfaces::msg::MpcDebug {};
        debug.header.frame_id = armor_target_.header.frame_id;
        if (!armor_target_.tracking) debug.header.stamp = this->now();
        debug.target_header = armor_target_.header;
        debug.tracking = armor_target_.tracking;
        debug.reference_valid = control_msg.reference_valid;
        debug.status = control_msg.reference_status;
        mpc_detail_pub_->publish(std::move(debug));
    }

    update_feed_rate(control_msg);
    publishMarkers(armor_target_, control_msg);
    gimbal_pub_->publish(std::make_unique<rm_interfaces::msg::GimbalCmd>(std::move(control_msg)));
}

/**
 * @brief 初始化 marker 类型
 * 
 */
void ArmorSolverNode::initMarkers() noexcept {
    // Visualization Marker Publisher
    // See http://wiki.ros.org/rviz/DisplayTypes/Marker
    position_marker_.ns = "position";
    position_marker_.type = visualization_msgs::msg::Marker::SPHERE;
    position_marker_.scale.x = position_marker_.scale.y = position_marker_.scale.z = 0.1;
    position_marker_.color.a = 0.5;
    position_marker_.color.g = 1.0;
    linear_v_marker_.type = visualization_msgs::msg::Marker::ARROW;
    linear_v_marker_.ns = "linear_v";
    linear_v_marker_.scale.x = 0.03;
    linear_v_marker_.scale.y = 0.05;
    linear_v_marker_.color.a = 0.5;
    linear_v_marker_.color.r = 1.0;
    linear_v_marker_.color.g = 1.0;
    angular_v_marker_.type = visualization_msgs::msg::Marker::ARROW;
    angular_v_marker_.ns = "angular_v";
    angular_v_marker_.scale.x = 0.03;
    angular_v_marker_.scale.y = 0.05;
    angular_v_marker_.color.a = 0.5;
    angular_v_marker_.color.b = 1.0;
    angular_v_marker_.color.g = 1.0;
    armors_marker_.ns = "filtered_armors";
    armors_marker_.type = visualization_msgs::msg::Marker::CUBE;
    armors_marker_.scale.x = 0.03;
    armors_marker_.scale.z = 0.125;
    armors_marker_.color.a = 0.5;
    armors_marker_.color.b = 1.0;
    selection_marker_.ns = "selection";
    selection_marker_.type = visualization_msgs::msg::Marker::SPHERE;
    selection_marker_.scale.x = selection_marker_.scale.y = selection_marker_.scale.z = 0.1;
    selection_marker_.color.a = 0.5;
    selection_marker_.color.g = 1.0;
    selection_marker_.color.r = 1.0;
    trajectory_marker_.ns = "trajectory";
    trajectory_marker_.type = visualization_msgs::msg::Marker::SPHERE_LIST;
    trajectory_marker_.scale.x = trajectory_marker_.scale.y = trajectory_marker_.scale.z = 0.0173;
    trajectory_marker_.color.a = 0.5;
    trajectory_marker_.color.r = 1.0;
    trajectory_marker_.color.g = 0.0;
    trajectory_marker_.color.b = 0.0;
    trajectory_marker_.points.clear();
    marker_pub_ =
        this->create_publisher<visualization_msgs::msg::MarkerArray>("armor_solver/marker", 10);
}

/**
 * @brief 初始化卡尔曼滤波器
 * 
 */
void ArmorSolverNode::init_robot_ekf() {
    // update_Q - process noise covariance matrix
    q_pos_v_ = declare_parameter("ekf.lmtd_top_model.q_pos_v", 20.0);
    q_orientation_yaw_v_ = declare_parameter("ekf.lmtd_top_model.q_orientation_yaw_v", 800.0);

    // 辅助函数：生成 2x2 的 CV 模型协方差块，减少重复代码
    // sp_vision
    auto make_q_block = [this](double s2) {
        double t = dt_, t2 = t * t, t3 = t2 * t, t4 = t3 * t;
        Eigen::Matrix2d block;
        // 这里的 t几 是 t^x ,不是 t*x，注意区分
        // clang-format off
        block <<    t4 * s2 / 4, t3 * s2 / 2, 
                    t3 * s2 / 2, t2 * s2;
        // clang-format on
        return block;
    };

    // 整车模型
    // xa = x_armor, xc = x_robot_center
    // state: xc, v_xc, yc, v_yc, zc, v_zc, yaw, v_yaw, r, d_zc
    // measurement: yaw, pitch, distance, angle
    // f - Process function
    auto f_sys = Predict(0.005); // 初始值，后续会更新
    // h - Observation function
    auto h_sys = Measure();

    auto u_q_sys = [this, make_q_block]() {
        Eigen::Matrix<double, X_N, X_N> q = Eigen::Matrix<double, X_N, X_N>::Zero();
        // 使用块操作填充对角线，逻辑清晰且不易出错
        // sp_vison
        q.block<2, 2>(0, 0) = make_q_block(q_pos_v_); // X
        q.block<2, 2>(2, 2) = make_q_block(q_pos_v_); // Y
        q.block<2, 2>(4, 4) = make_q_block(q_pos_v_); // Z
        q.block<2, 2>(6, 6) = make_q_block(q_orientation_yaw_v_); // Yaw

        q(8, 8) = 0.0; // r
        q(9, 9) = 0.0; // dr
        q(10, 10) = 0.0; // dz1
        q(11, 11) = 0.0; // dz2

        return q;
    };

    // sp_vision
    // 观测噪声协方差矩阵，即当角度误差较大时，适当增加噪声协方差，降低该观测的权重
    tracker_->single_armor_r_scale =
        declare_parameter("ekf.lmtd_top_model.single_armor_r_scale", 4.0);
    if (!std::isfinite(tracker_->single_armor_r_scale) || tracker_->single_armor_r_scale < 1.0) {
        throw std::invalid_argument("ekf.lmtd_top_model.single_armor_r_scale must be finite and >= 1");
    }
    auto u_r_sys = [this](const Eigen::Matrix<double, Z_N, 1>& z) {
        auto center_yaw = z[0];
        auto delta_angle = reduced_angle(z[3] - center_yaw);
        Eigen::DiagonalMatrix<double, Z_N> r;
        r.diagonal() << 4e-3, 4e-3, std::log(std::abs(delta_angle) + 1) + 1,
            std::log(std::abs(z[2]) + 1) / 200 + 9e-2;
        r.diagonal() *= tracker_->observation_r_scale;
        return r;
    };
    // 观测量 ypda 的角度保护
    auto u_i_sys = [](const Eigen::Matrix<double, Z_N, 1>& z,
                      const Eigen::Matrix<double, Z_N, 1>& z_pri) {
        Eigen::Matrix<double, Z_N, 1> innovation = z - z_pri;
        innovation(0) = reduced_angle(innovation(0));
        innovation(3) = reduced_angle(innovation(3));
        return innovation;
    };

    // P - error estimate covariance matrix
    Eigen::DiagonalMatrix<double, X_N> p0_sys;
    Eigen::VectorXd P0_dig { { 1, 64, 1, 64, 1, 64, 0.4, 100, 1, 1, 1, 1 } };
    p0_sys = P0_dig.asDiagonal();
    tracker_->ekf =
        std::make_unique<RobotStateEKF>(f_sys, h_sys, u_q_sys, u_r_sys, p0_sys, u_i_sys);
}

void ArmorSolverNode::armorFrameWorkerLoop() {
    while (!should_stop_armor_frame_worker_.load()) {
        // 获得数据
        qd::utils::ArmorFrame armor_frame;
        if (!state_machine_.waitAndPopLatestArmorFrame(armor_frame)) {
            continue;
        }

        // ekf 更新处理
        auto armors_msg = std::make_shared<rm_interfaces::msg::Armors>();
        armors_msg->header = armor_frame.header;
        armors_msg->armors = std::move(armor_frame.armors);

        std::vector<rm_interfaces::msg::Armor> reprojected_armors;
        if (!processArmors(armors_msg, armor_frame.camera_info, reprojected_armors)) {
            continue;
        }

        // 发布装甲板（move 出 armors，避免再次拷贝）
        publishArmors(std::move(*armors_msg));

        // 发布可视化
        if (armor_frame.image.empty() || result_img_pub_.getNumSubscribers() == 0) {
            continue;
        }

        ResultImageTask result_image_task;
        result_image_task.header = std::move(armor_frame.header);
        result_image_task.image = std::move(armor_frame.image);
        result_image_task.reprojected_armors = std::move(reprojected_armors);
        {
            std::lock_guard<std::mutex> lock(result_image_mutex_);
            pending_result_image_task_ = std::move(result_image_task);
        }
        result_image_cv_.notify_one();
    }
}

void ArmorSolverNode::publishArmors(rm_interfaces::msg::Armors&& armors_msg) {
    auto result_msg = std::make_unique<rm_interfaces::msg::Armors>(std::move(armors_msg));
    armors_pub_->publish(std::move(result_msg));
}

void ArmorSolverNode::publishEkfUpdateDebug(const std_msgs::msg::Header& header) {
    for (const auto& record: tracker_->ekf_update_debug_records) {
        rm_interfaces::msg::EkfUpdateDebug msg;
        msg.header = header;
        msg.frame_board_count = record.frame_board_count;
        msg.accepted_update_count = record.accepted_update_count;
        msg.update_index = record.update_index;
        msg.armor_index = record.armor_index;
        msg.best_offset = record.best_offset;

        const auto& prior = record.prior_state;
        msg.prior_xc = prior(0);
        msg.prior_vxc = prior(1);
        msg.prior_yc = prior(2);
        msg.prior_vyc = prior(3);
        msg.prior_yaw = prior(6);
        msg.prior_v_yaw = prior(7);
        msg.prior_r = prior(8);
        msg.prior_dr = prior(9);

        msg.measurement_armor_x = record.measurement_armor_position.x();
        msg.measurement_armor_y = record.measurement_armor_position.y();
        msg.measurement_armor_z = record.measurement_armor_position.z();
        msg.measurement_yaw = record.measurement_yaw;
        msg.raw_pnp_yaw = record.raw_pnp_yaw;
        msg.single_or_double_optimized_yaw = record.optimized_yaw;

        msg.predicted_armor_x = record.predicted_armor_position.x();
        msg.predicted_armor_y = record.predicted_armor_position.y();
        msg.predicted_armor_z = record.predicted_armor_position.z();
        msg.predicted_armor_yaw = record.predicted_armor_yaw;

        msg.innovation_position_yaw = record.innovation(0);
        msg.innovation_pitch = record.innovation(1);
        msg.innovation_distance = record.innovation(2);
        msg.innovation_armor_yaw = record.innovation(3);
        msg.mahalanobis = record.mahalanobis;
        msg.nis = record.nis;

        const auto& posterior = record.posterior_state;
        msg.posterior_xc = posterior(0);
        msg.posterior_vxc = posterior(1);
        msg.posterior_yc = posterior(2);
        msg.posterior_vyc = posterior(3);
        msg.posterior_yaw = posterior(6);
        msg.posterior_v_yaw = posterior(7);
        msg.posterior_r = posterior(8);
        msg.posterior_dr = posterior(9);

        ekf_update_debug_pub_->publish(msg);
    }
}

std::vector<rm_interfaces::msg::Armor> ArmorSolverNode::getReprojectedArmors() {
    if (solveYawPnP_ == nullptr || !armor_target_.tracking || tracker_ == nullptr
        || !solveYawPnP_->check_camera_params())
    {
        return {};
    }

    std::vector<rm_interfaces::msg::Armor> reprojected_armors;
    const auto armor_poses = qd::utils::getArmorPosesFromState(
        tracker_->target_state,
        armor_target_.armors_num,
        armor_target_.radius_list,
        armor_target_.dz_list
    );

    const std::string tracked_number = tracker_->tracked_id;
    const std::string armor_type = tracker_->tracked_armor.type;
    reprojected_armors.reserve(armor_poses.size());

    for (const auto& pose: armor_poses) {
        rm_interfaces::msg::Armor reprojected_armor;
        reprojected_armor.number = tracked_number;
        reprojected_armor.type = armor_type;

        reprojected_armor.pose.position.x = pose.position.x();
        reprojected_armor.pose.position.y = pose.position.y();
        reprojected_armor.pose.position.z = pose.position.z();

        const auto proj_pts =
            solveYawPnP_->projected_points(pose.position, pose.yaw, tracked_number, armor_type);

        for (size_t j = 0; j < 4 && j < proj_pts.size(); ++j) {
            reprojected_armor.image_points[j].x = proj_pts[j].x;
            reprojected_armor.image_points[j].y = proj_pts[j].y;
        }

        reprojected_armors.push_back(std::move(reprojected_armor));
    }

    return reprojected_armors;
}

void ArmorSolverNode::drawArmors(
    cv::Mat& img,
    const std::vector<rm_interfaces::msg::Armor>& armors,
    const std::vector<rm_interfaces::msg::Armor>& reprojected_armors,
    bool is_rgb
) {
    const auto reprojected_point_color = makeDrawColor(255, 255, 0, is_rgb);
    const auto reprojected_line_color = makeDrawColor(0, 255, 255, is_rgb);
    const auto connect_line_color = makeDrawColor(255, 165, 0, is_rgb);

    std::vector<std::vector<cv::Point>> all_armor_pts;
    for (const auto& armor: reprojected_armors) {
        std::vector<cv::Point> pts;
        for (const auto& pt: armor.image_points) {
            cv::Point p(static_cast<int>(pt.x), static_cast<int>(pt.y));
            pts.push_back(p);
            cv::circle(img, p, 4, reprojected_point_color, 1);
        }
        if (pts.size() == 4) {
            cv::line(img, pts[0], pts[1], reprojected_line_color, 1);
            cv::line(img, pts[1], pts[2], reprojected_line_color, 1);
            cv::line(img, pts[2], pts[3], reprojected_line_color, 1);
            cv::line(img, pts[3], pts[0], reprojected_line_color, 1);
            all_armor_pts.push_back(std::move(pts));
        }
    }

    const size_t num = all_armor_pts.size();
    for (size_t i = 0; i < num; ++i) {
        const auto& curr_pts = all_armor_pts[i];
        const auto& next_pts = all_armor_pts[(i + 1) % num];
        cv::line(img, curr_pts[3], next_pts[0], connect_line_color, 2);
        cv::line(img, curr_pts[2], next_pts[1], connect_line_color, 1);
    }
}

void ArmorSolverNode::resultImagePublishLoop() {
    while (true) {
        std::optional<ResultImageTask> result_image_task;

        {
            std::unique_lock<std::mutex> lock(result_image_mutex_);
            result_image_cv_.wait(lock, [this] {
                return should_stop_result_image_publish_.load()
                    || pending_result_image_task_.has_value();
            });

            if (should_stop_result_image_publish_.load() && !pending_result_image_task_) {
                break;
            }

            result_image_task = std::move(pending_result_image_task_);
            pending_result_image_task_.reset();
        }

        if (result_image_task) {
            publishResultImage(std::move(*result_image_task));
        }
    }
}

void ArmorSolverNode::publishResultImage(ResultImageTask result_image_task) {
    if (result_image_task.image.empty()) {
        return;
    }

    drawArmors(result_image_task.image, {}, result_image_task.reprojected_armors, true);

    auto result_msg = cv_bridge::CvImage(
                          result_image_task.header,
                          sensor_msgs::image_encodings::RGB8,
                          result_image_task.image
    )
                          .toImageMsg();
    result_img_pub_.publish(result_msg);
}

/**
 * @brief 识别节点消息处理逻辑
 * 
 * @param armors_msg 
 */
bool ArmorSolverNode::processArmors(
    const rm_interfaces::msg::Armors::SharedPtr& armors_msg,
    const sensor_msgs::msg::CameraInfo& camera_info,
    std::vector<rm_interfaces::msg::Armor>& reprojected_armors
) {
    std::lock_guard<std::mutex> lock(solver_state_mutex_);

    // Lazy initialize solver owing to weak_from_this() can't be called in constructor
    if (solver_ == nullptr) {
        solver_ = std::make_unique<Solver>(weak_from_this());
    }

    if (solveYawPnP_ == nullptr && enable_YawPnP) {
        FYT_INFO("armor_solver", "init solveYawPnP_");
        solveYawPnP_ = std::make_unique<SolveYawPnP>(weak_from_this());
        FYT_INFO("armor_solver", "init solveYawPnP_ success");
    }

    // 设置 solveYawPnP 的内参（仅在内参实际变化时执行 clone + set_camera_params）
    updateSolveYawPnPCameraIfChanged(camera_info);

    const auto source_header = armors_msg->header;

    // Tranform armor position from image frame to world coordinate
    for (auto& armor: armors_msg->armors) {
        geometry_msgs::msg::PoseStamped ps;
        ps.header = source_header;
        ps.pose = armor.pose;
        try {
            // 加 0.01s 等待 tf ，服务通信过来时太快，tf 还没准备好，导致帧率砍半
            armor.pose = tf2_buffer_->transform(ps, target_frame_, tf2::durationFromSec(0.01)).pose;

            //听其他队伍会把前哨识别成哨兵，这里加保险
            if (armor.pose.position.z > 0.5 && armor.number == "sentry") {
                armor.number = "outpost";
                FYT_WARN("armor_solver", "armor number detector error ");
            }

        } catch (const tf2::TransformException& ex) {
            FYT_ERROR("armor_solver", "Transform error: {}", ex.what());
            return false;
        }
    }
    armors_msg->header.frame_id = target_frame_;

    // Filter abnormal armors 去除不符合的装甲板
    armors_msg->armors.erase(
        std::remove_if(
            armors_msg->armors.begin(),
            armors_msg->armors.end(),
            [this](const rm_interfaces::msg::Armor& armor) {
                auto p = armor.pose.position;
                auto armor_pose = Eigen::Vector3d(p.x, p.y, p.z);
                // 判断不要的装甲板
                return armor_pose.norm() > max_armor_distance_;
            }
        ),
        armors_msg->armors.end()
    );

    // 保存目标坐标系下、进入 SingleArmor/DoubleArmor 优化前的原始 PnP yaw。
    std::vector<double> raw_pnp_yaws;
    raw_pnp_yaws.reserve(armors_msg->armors.size());
    for (const auto& armor: armors_msg->armors) {
        raw_pnp_yaws.emplace_back(orientationToYaw(armor.pose.orientation));
    }

    // Init message
    rm_interfaces::msg::Measurement measure_msg;
    rm_interfaces::msg::Target target_msg;
    rclcpp::Time time = armors_msg->header.stamp;
    target_msg.header.stamp = time;
    target_msg.header.frame_id = target_frame_;

    // Update tracker
    if (tracker_->tracker_state == TrackerState::LOST) {
        //对所有装甲板进行三分法求yaw
        if (solveYawPnP_) {
            solveYawPnP_
                ->solve(armors_msg, source_header, M_PI / 4., tracker_->tracked_id, tf2_buffer_);
        }

        tracker_->init(armors_msg);

    } else {
        //更新predictEKF的dt
        dt_ = (time - last_time_).seconds();

        if (dt_ > filter_reset_dt_thres_) {
            FYT_WARN(
                "armor_solver",
                "dt {:.3f}s > {:.3f}s, reset tracker EKF",
                dt_,
                filter_reset_dt_thres_
            );
            tracker_->init(armors_msg);
            target_msg.tracking = false;
            armor_target_ = target_msg;
            target_pub_->publish(std::make_unique<rm_interfaces::msg::Target>(std::move(target_msg))
            );
            last_time_ = time;
            heartbeat_->publish();
            reprojected_armors.clear();
            return true;
        }

        tracker_->lost_thres = std::max(1, std::abs(static_cast<int>(lost_time_thres_ / dt_)));

        // 更新 EKF 的预测时间 dt
        tracker_->ekf->setPredictFunc(Predict { dt_ });

        //三分法求yaw
        if (solveYawPnP_) {
            // 先验推进到当前图像时刻；跟踪器内部仍只执行一次完整 EKF 预测。
            const double image_time_yaw =
                reduced_angle(tracker_->target_state(6) + tracker_->target_state(7) * dt_);
            solveYawPnP_->solve(
                armors_msg,
                source_header,
                image_time_yaw,
                tracker_->tracked_id,
                tf2_buffer_
            );
        }

        // 更新模型
        tracker_->collect_ekf_update_debug = ekf_update_debug_pub_->get_subscription_count() > 0;
        tracker_->update(armors_msg, raw_pnp_yaws);
        publishEkfUpdateDebug(armors_msg->header);

        // 更新跟踪状态
        if (tracker_->tracker_state == TrackerState::DETECTING) {
            target_msg.tracking = false;
        } else if (tracker_->tracker_state == TrackerState::TRACKING || tracker_->tracker_state == TrackerState::TEMP_LOST)
        {
            target_msg.tracking = true;
        }
    }

    if (target_msg.tracking) {
        const auto& tracked_pose = tracker_->tracked_armor.pose;
        tf2::Quaternion tracked_q;
        tf2::fromMsg(tracked_pose.orientation, tracked_q);
        double armor_roll = 0.0;
        double armor_pitch = 0.0;
        double armor_yaw = 0.0;
        tf2::Matrix3x3(tracked_q).getRPY(armor_roll, armor_pitch, armor_yaw);
        // 同时发布直角坐标观测量和对应球坐标，便于调试 EKF 输入
        measure_msg.x = tracked_pose.position.x;
        measure_msg.y = tracked_pose.position.y;
        measure_msg.z = tracked_pose.position.z;
        measure_msg.center_yaw = tracker_->measurement(0);
        measure_msg.pitch = tracker_->measurement(1);
        measure_msg.distance = tracker_->measurement(2);
        measure_msg.yaw = tracker_->measurement(3);
        measure_msg.armor_pitch = armor_pitch;
        measure_msg.armor_roll = armor_roll;
        measure_pub_->publish(
            std::make_unique<rm_interfaces::msg::Measurement>(std::move(measure_msg))
        );

        // Store and Publish the target_msg
        // Fill target message
        const auto& state = tracker_->target_state;
        target_msg.id = tracker_->tracked_id;
        target_msg.armors_num = static_cast<int>(tracker_->tracked_armors_num);
        target_msg.position.x = state(0);
        target_msg.velocity.x = state(1);
        target_msg.position.y = state(2);
        target_msg.velocity.y = state(3);
        target_msg.position.z = state(4);
        target_msg.velocity.z = state(5);
        target_msg.yaw = state(6);
        target_msg.v_yaw = state(7);
        target_msg.top_level = 0; // 兼容旧消息字段，已移除旋转分级。
        //填充每块装甲板的高度差
        target_msg.dz_list.clear();
        for (const auto& dz: tracker_->dz_list_) {
            target_msg.dz_list.emplace_back(dz);
        }
        target_msg.radius_list.clear();
        for (const auto& r: tracker_->radius_list_) {
            target_msg.radius_list.emplace_back(r);
        }

        // NIS chi-square consistency test
        target_msg.nis = tracker_->ekf->getNIS();
    }
    armor_target_ = target_msg;
    target_pub_->publish(std::make_unique<rm_interfaces::msg::Target>(std::move(target_msg)));

    last_time_ = time;
    reprojected_armors = getReprojectedArmors();

    heartbeat_->publish();
    return true;
}

/**
 * @brief 发布 marker
 * 
 * @param target_msg 机器人状态信息
 * @param gimbal_cmd 瞄准目标位置
 */
void ArmorSolverNode::publishMarkers(
    const rm_interfaces::msg::Target& target_msg,
    const rm_interfaces::msg::GimbalCmd& gimbal_cmd
) noexcept {
    position_marker_.header = target_msg.header;
    linear_v_marker_.header = target_msg.header;
    angular_v_marker_.header = target_msg.header;
    armors_marker_.header = target_msg.header;
    selection_marker_.header = target_msg.header;
    trajectory_marker_.header = target_msg.header;

    visualization_msgs::msg::MarkerArray marker_array;

    if (target_msg.tracking) {
        // double yaw = target_msg.yaw;
        double xc = target_msg.position.x, yc = target_msg.position.y, zc = target_msg.position.z;
        double vx = target_msg.velocity.x, vy = target_msg.velocity.y, vz = target_msg.velocity.z;

        // 整车中心位置
        position_marker_.action = visualization_msgs::msg::Marker::ADD;
        position_marker_.pose.position.x = xc;
        position_marker_.pose.position.y = yc;
        position_marker_.pose.position.z = zc;

        // 整车中心速度
        linear_v_marker_.action = visualization_msgs::msg::Marker::ADD;
        linear_v_marker_.points.clear();
        linear_v_marker_.points.emplace_back(position_marker_.pose.position);
        geometry_msgs::msg::Point arrow_end = position_marker_.pose.position;
        arrow_end.x += vx;
        arrow_end.y += vy;
        arrow_end.z += vz;
        linear_v_marker_.points.emplace_back(arrow_end);

        // 角度速度方向
        angular_v_marker_.action = visualization_msgs::msg::Marker::ADD;
        angular_v_marker_.points.clear();
        angular_v_marker_.points.emplace_back(position_marker_.pose.position);
        arrow_end = position_marker_.pose.position;
        arrow_end.z += target_msg.v_yaw / M_PI;
        angular_v_marker_.points.emplace_back(arrow_end);

        // 装甲板位置和朝向
        armors_marker_.action = visualization_msgs::msg::Marker::ADD;
        armors_marker_.scale.y = tracker_->tracked_armor.type == "small" ? 0.135 : 0.23;
        // Draw armors（由 rm_utils 根据状态量统一推导所有装甲板 xyz + yaw）
        const auto armor_poses = qd::utils::getArmorPosesFromState(
            tracker_->target_state,
            target_msg.armors_num,
            target_msg.radius_list,
            target_msg.dz_list
        );
        for (size_t i = 0; i < armor_poses.size(); i++) {
            const auto& pose = armor_poses[i];
            armors_marker_.id = i;
            armors_marker_.pose.position.x = pose.position.x();
            armors_marker_.pose.position.y = pose.position.y();
            armors_marker_.pose.position.z = pose.position.z();
            tf2::Quaternion q;
            q.setRPY(0, target_msg.id == "outpost" ? -0.2618 : 0.2618, pose.yaw);
            armors_marker_.pose.orientation = tf2::toMsg(q);
            marker_array.markers.emplace_back(armors_marker_);
        }

        // 瞄准点位置
        selection_marker_.action = visualization_msgs::msg::Marker::ADD;
        selection_marker_.points.clear();
        selection_marker_.pose.position.y = gimbal_cmd.distance * sin(gimbal_cmd.yaw);
        selection_marker_.pose.position.x = gimbal_cmd.distance * cos(gimbal_cmd.yaw);
        selection_marker_.pose.position.z =
            -gimbal_cmd.distance * sin(gimbal_cmd.pitch);

        // 预测弹道位置
        trajectory_marker_.action = visualization_msgs::msg::Marker::ADD;
        trajectory_marker_.points.clear();
        trajectory_marker_.header.frame_id = gimble_frame_;
        for (const auto& point: solver_->getTrajectory()) {
            geometry_msgs::msg::Point p;
            p.x = point.first;
            p.z = point.second;
            trajectory_marker_.points.emplace_back(p);
        }
        if (gimbal_cmd.fire_advice) {
            trajectory_marker_.color.r = 0;
            trajectory_marker_.color.g = 1;
            trajectory_marker_.color.b = 0;
        } else {
            trajectory_marker_.color.r = 1;
            trajectory_marker_.color.g = 1;
            trajectory_marker_.color.b = 1;
        }
    } else {
        position_marker_.action = visualization_msgs::msg::Marker::DELETE;
        linear_v_marker_.action = visualization_msgs::msg::Marker::DELETE;
        angular_v_marker_.action = visualization_msgs::msg::Marker::DELETE;
        armors_marker_.action = visualization_msgs::msg::Marker::DELETE;
        trajectory_marker_.action = visualization_msgs::msg::Marker::DELETE;
        selection_marker_.action = visualization_msgs::msg::Marker::DELETE;
    }

    marker_array.markers.emplace_back(position_marker_);
    marker_array.markers.emplace_back(trajectory_marker_);
    marker_array.markers.emplace_back(linear_v_marker_);
    marker_array.markers.emplace_back(angular_v_marker_);
    marker_array.markers.emplace_back(armors_marker_);
    marker_array.markers.emplace_back(selection_marker_);
    marker_pub_->publish(
        std::make_unique<visualization_msgs::msg::MarkerArray>(std::move(marker_array))
    );
}

void ArmorSolverNode::updateSolveYawPnPCameraIfChanged(
    const sensor_msgs::msg::CameraInfo& camera_info
) {
    if (solveYawPnP_ == nullptr) {
        return;
    }

    const bool k_changed = !camera_params_cached_
        || !std::equal(camera_info.k.begin(), camera_info.k.end(), last_camera_k_.begin());
    const bool d_changed = !camera_params_cached_ || camera_info.d.size() != last_camera_d_.size()
        || !std::equal(camera_info.d.begin(), camera_info.d.end(), last_camera_d_.begin());

    if (!k_changed && !d_changed) {
        return;
    }

    cv::Mat camera_matrix;
    cv::Mat distortion_coefficients;
    getCameraParams(camera_info, camera_matrix, distortion_coefficients);
    if (camera_matrix.empty() || distortion_coefficients.empty()) {
        return;
    }

    solveYawPnP_->set_camera_params(camera_matrix, distortion_coefficients);
    std::copy(camera_info.k.begin(), camera_info.k.end(), last_camera_k_.begin());
    last_camera_d_ = camera_info.d;
    camera_params_cached_ = true;
}

/**
 * @brief 服务通信回调，设置是否进行自瞄跟踪，有状态机后废弃
 * 
 * @param request 
 * @param response 
 */
void ArmorSolverNode::setModeCallback(
    const std::shared_ptr<rm_interfaces::srv::SetMode::Request> request,
    std::shared_ptr<rm_interfaces::srv::SetMode::Response> response
) {
    response->success = true;

    VisionMode mode = static_cast<VisionMode>(request->mode);
    std::string mode_name = visionModeToString(mode);
    if (mode_name == "UNKNOWN") {
        FYT_ERROR("armor_solver", "Invalid mode: {}", request->mode);
        return;
    }

    switch (mode) {
        case VisionMode::AUTO_AIM_RED:
        case VisionMode::AUTO_AIM_BLUE: {
            enable_ = true;
            break;
        }
        default: {
            enable_ = false;
            break;
        }
    }

    FYT_WARN("armor_solver", "Set Mode to {}", visionModeToString(mode));
}

/**
 * @brief 串口节点回调，更新弹速及 MPC 姿态/角速度反馈
 * 
 * @param serial_data 电控上报的数据，其中 bullet_speed 单位为米每秒。
 */
void ArmorSolverNode::serialCallback(
    const rm_interfaces::msg::SerialReceiveData::ConstSharedPtr serial_data
) {
    const auto received = std::chrono::steady_clock::now();
    const double bullet_speed = serial_data->bullet_speed;
    std::lock_guard<std::mutex> lock(solver_state_mutex_);
    if (solver_ == nullptr) {
        solver_ = std::make_unique<Solver>(weak_from_this());
    }

    if (heat_enabled_) {
        const auto& f = serial_data->judge_system_data;
        heat_manager_.observe(
            {f.barrel_heat, f.heat_limit, f.cooling_value, f.heat_age_ms,
             f.heat_valid, f.referee_online},
            received,
            heat_config_
        );
    }
    solver_->update_bullet_speed(bullet_speed);
    solver_->update_feedback(*serial_data);
    tracking_monitor_.enqueue(*serial_data, received);
    publish_aligned_feedback();
}

void ArmorSolverNode::reset_tracking_monitor() {
    tracking_monitor_.reset();
    accuracy_manager_.reset();
    accuracy_status_ = "no_reference";
}

void ArmorSolverNode::publish_aligned_feedback() {
    if (!tracking_monitor_.has_ready_feedback()) {
        return;
    }
    const bool debug = tracking_debug_pub_->get_subscription_count() > 0;
    const bool rmse = tracking_rmse_pub_->get_subscription_count() > 0;
    while (const auto result = tracking_monitor_.next(debug || rmse)) {
        if (debug && result->tracking_valid) {
            tracking_debug_pub_->publish(result->sample);
        }
        if (rmse && result->tracking_valid) {
            tracking_rmse_pub_->publish(result->stats);
        }
        if (!accuracy_active_) {
            continue;
        }
        if (result->new_segment) {
            accuracy_manager_.reset();
        }
        accuracy_status_ = "waiting_feedback";
        const auto sample_ns = rclcpp::Time(result->sample.header.stamp).nanoseconds();
        const auto age_ns = now().nanoseconds() - sample_ns;
        if (age_ns >= accuracy_config_.feedback_timeout_ms * 1e6
            || std::chrono::steady_clock::now() - result->received
                >= std::chrono::duration<double, std::milli>(accuracy_config_.feedback_timeout_ms))
        {
            continue;
        }
        const auto msg = accuracy_manager_.observe(
            result->sample,
            result->distance_m,
            result->armor_index,
            result->received
        );
        if (msg && accuracy_debug_) {
            accuracy_pub_->publish(*msg);
        }
    }
}

void ArmorSolverNode::declare_bounded(const char* name, double value, double low, double high) {
    rcl_interfaces::msg::ParameterDescriptor descriptor;
    descriptor.floating_point_range.resize(1);
    auto& range = descriptor.floating_point_range.front();
    range.from_value = low;
    range.to_value = high;
    declare_parameter(name, value, descriptor);
}

void ArmorSolverNode::init_accuracy_monitor() {
    declare_parameter("accuracy_manager.enable", true);
    declare_parameter("accuracy_manager.debug", true);
    declare_parameter("accuracy_manager.control_feed_rate", false);
    const auto& defaults = accuracy_config_;
    declare_bounded(
        "accuracy_manager.horizontal_tolerance_mm",
        defaults.horizontal_tolerance_mm,
        0.01,
        10000.0
    );
    declare_bounded(
        "accuracy_manager.vertical_tolerance_mm",
        defaults.vertical_tolerance_mm,
        0.01,
        10000.0
    );
    declare_bounded(
        "accuracy_manager.statistics_window_ms",
        defaults.statistics_window_ms,
        1.0,
        60000.0
    );
    declare_bounded(
        "accuracy_manager.feedback_timeout_ms",
        defaults.feedback_timeout_ms,
        1.0,
        60000.0
    );
    accuracy_pub_ = create_publisher<rm_interfaces::msg::AccuracyDebug>(
        "armor_solver/accuracy_debug",
        rclcpp::SensorDataQoS()
    );
    accuracy_timer_ = create_wall_timer(
        std::chrono::milliseconds(50),
        std::bind(&ArmorSolverNode::refresh_accuracy_monitor, this)
    );
}

void ArmorSolverNode::refresh_accuracy_monitor() {
    const auto params = get_parameters(
        { "accuracy_manager.enable",
          "accuracy_manager.debug",
          "accuracy_manager.horizontal_tolerance_mm",
          "accuracy_manager.vertical_tolerance_mm",
          "accuracy_manager.statistics_window_ms",
          "accuracy_manager.feedback_timeout_ms",
          "accuracy_manager.control_feed_rate" }
    );
    const AccuracyConfig config { params[2].as_double(),
                                  params[3].as_double(),
                                  params[4].as_double(),
                                  params[5].as_double() };
    std::lock_guard<std::mutex> lock(solver_state_mutex_);
    accuracy_debug_ = params[1].as_bool() && accuracy_pub_->get_subscription_count() > 0;
    control_feed_rate_ = params[6].as_bool();
    accuracy_active_ = params[0].as_bool() && (control_feed_rate_ || accuracy_debug_)
        && accuracy_manager_.configure(config);
    if (!accuracy_active_) {
        accuracy_manager_.reset();
        return;
    }
    accuracy_config_ = config;
    if (accuracy_manager_.expire(std::chrono::steady_clock::now(), now().nanoseconds())) {
        accuracy_status_ = "feedback_timeout";
    }
    if (!accuracy_debug_ || accuracy_manager_.has_sample()) {
        return;
    }
    // 没有有效样本时也要覆盖可视化工具中的上次读数，不能把无数据画成 0%。
    rm_interfaces::msg::AccuracyDebug msg;
    msg.header.stamp = now();
    msg.header.frame_id = target_frame_;
    msg.status = accuracy_status_;
    msg.statistics_window_ms = config.statistics_window_ms;
    const double missing = std::numeric_limits<double>::quiet_NaN();
    msg.distance_m = missing;
    msg.yaw_total_error = missing;
    msg.pitch_total_error = missing;
    msg.yaw_threshold_rad = missing;
    msg.pitch_threshold_rad = missing;
    msg.pass_ratio = missing;
    accuracy_pub_->publish(msg);
}

void ArmorSolverNode::init_heat_monitor() {
    heat_enabled_ = declare_parameter("heat_manager.enable", true);
    declare_parameter("heat_manager.debug", true);
    const HeatConfig defaults;
    declare_parameter("heat_manager.control_feed_rate", defaults.control_feed_rate);
    declare_bounded("heat_manager.reserve_heat", defaults.reserve_heat, 0.0, 65535.0);
    declare_bounded("heat_manager.feedback_timeout_ms", defaults.feedback_timeout_ms, 1.0, 65534.0);
    declare_bounded(
        "heat_manager.rate_limit_window_ms", defaults.rate_limit_window_ms, 1.0, 65534.0
    );
    declare_bounded("heat_manager.warning_enter_ratio", defaults.warning_enter_ratio, 0.0, 1.0);
    declare_bounded("heat_manager.warning_exit_ratio", defaults.warning_exit_ratio, 0.0, 1.0);
    declare_bounded(
        "heat_manager.model_error_threshold",
        defaults.model_error_threshold,
        0.01,
        65535.0
    );
    declare_bounded("heat_manager.statistics_window_s", defaults.statistics_window_s, 0.01, 60.0);
    heat_pub_ = create_publisher<rm_interfaces::msg::HeatDebug>(
        "armor_solver/heat_debug", rclcpp::SensorDataQoS()
    );
    // 首条指令前加载控制开关，避免启动时短暂绕过热量限制。
    publish_heat_debug();
    heat_timer_ = create_wall_timer(
        std::chrono::milliseconds(50), std::bind(&ArmorSolverNode::publish_heat_debug, this)
    );
}

void ArmorSolverNode::update_feed_rate(rm_interfaces::msg::GimbalCmd& cmd) {
    const auto command_time = std::chrono::steady_clock::now();
    // 发指令时逐帧检查，不能等到下一次参数刷新才解除过期的速度。
    if (accuracy_active_ && accuracy_manager_.expire(command_time, now().nanoseconds())) {
        accuracy_status_ = "feedback_timeout";
    }
    uint8_t requested = cmd.reference_valid ? 1 : 0;
    if (cmd.reference_valid && accuracy_active_ && control_feed_rate_) {
        requested = accuracy_manager_.feed_rate_hz(tracking_monitor_.armor_start_ns());
    }
    if (!heat_enabled_) {
        cmd.feed_rate_hz = requested;
        return;
    }
    const auto result = heat_manager_.apply(
        cmd.reference_valid && cmd.fire_advice, requested, command_time, heat_config_
    );
    cmd.feed_rate_hz = result.feed_rate_hz;
    cmd.fire_advice = result.fire_advice;
}

void ArmorSolverNode::publish_heat_debug() {
    const auto params = get_parameters(
        {"heat_manager.enable", "heat_manager.debug", "heat_manager.feedback_timeout_ms",
         "heat_manager.warning_enter_ratio", "heat_manager.model_error_threshold",
         "heat_manager.statistics_window_s", "heat_manager.reserve_heat",
         "heat_manager.control_feed_rate", "heat_manager.rate_limit_window_ms",
         "heat_manager.warning_exit_ratio"}
    );
    HeatConfig config;
    config.feedback_timeout_ms = params[2].as_double();
    config.warning_enter_ratio = params[3].as_double();
    config.model_error_threshold = params[4].as_double();
    config.statistics_window_s = params[5].as_double();
    config.reserve_heat = params[6].as_double();
    config.control_feed_rate = params[7].as_bool();
    config.rate_limit_window_ms = params[8].as_double();
    config.warning_exit_ratio = params[9].as_double();
    if (config.warning_exit_ratio > config.warning_enter_ratio) {
        RCLCPP_WARN_THROTTLE(
            get_logger(), *get_clock(), 5000,
            "heat_manager.warning_exit_ratio exceeds warning_enter_ratio, disabling hysteresis"
        );
        config.warning_exit_ratio = config.warning_enter_ratio;
    }
    HeatState s;
    {
        std::lock_guard<std::mutex> lock(solver_state_mutex_);
        heat_enabled_ = params[0].as_bool();
        if (!heat_enabled_) {
            heat_manager_ = HeatManager{};
            return;
        }
        heat_config_ = config;
        s = heat_manager_.snapshot(std::chrono::steady_clock::now(), heat_config_);
    }
    if (!params[1].as_bool() || heat_pub_->get_subscription_count() == 0) {
        return;
    }
    rm_interfaces::msg::HeatDebug msg;
    msg.header.stamp = now();
    msg.status = static_cast<uint8_t>(s.status);
    msg.reason = s.reason;
    msg.feedback_valid = s.valid;
    msg.referee_online = s.online;
    msg.current_heat = s.heat;
    msg.heat_limit = s.limit;
    msg.cooling_value = s.cooling;
    msg.heat_ratio = s.ratio;
    msg.remaining_heat = s.remaining;
    msg.feedback_age_ms = s.age_ms;
    msg.feedback_interval_ms = s.interval_ms;
    msg.estimated_heat = s.estimated;
    msg.model_error = s.error;
    msg.model_warning = s.model_warning;
    msg.overheat = s.status == HeatStatus::OVERHEAT;
    msg.command_present = s.command_present;
    msg.protection_required = s.speed_limit_hz == 0;
    msg.control_enabled = config.control_feed_rate;
    msg.speed_limit_hz = s.speed_limit_hz;
    msg.requested_speed_hz = s.requested_speed_hz;
    msg.constraint_violation = s.violation;
    msg.input_speed = s.input;
    msg.output_speed = s.output;
    msg.speed_variation = s.difference;
    msg.speed_second_difference = s.second_difference;
    msg.total_variation = s.total_variation;
    heat_pub_->publish(msg);
}

} // namespace qd::auto_aim

#include "rclcpp_components/register_node_macro.hpp"

// Register the component with class_loader.
// This acts as a sort of entry point, allowing the component to be discoverable
// when its library is being loaded into a running process.
RCLCPP_COMPONENTS_REGISTER_NODE(qd::auto_aim::ArmorSolverNode)

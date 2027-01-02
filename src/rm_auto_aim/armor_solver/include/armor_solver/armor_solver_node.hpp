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

#ifndef ARMOR_SOLVER_SOLVER_NODE_HPP_
#define ARMOR_SOLVER_SOLVER_NODE_HPP_

// ros2
#include "sensor_msgs/msg/camera_info.hpp"
#include "sensor_msgs/msg/image.hpp"
#include "std_msgs/msg/header.hpp"
#include <image_transport/publisher.hpp>
#include <opencv2/opencv.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp/subscription.hpp>
#include <rm_interfaces/msg/detail/serial_receive_data__struct.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/create_timer_ros.h>
#include <tf2_ros/transform_listener.h>
#include <visualization_msgs/msg/marker_array.hpp>
// std
#include <array>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <vector>
// project
#include "armor_solver/armor_solver.hpp"
#include "armor_solver/armor_tracker.hpp"
#include "armor_solver/fire_advice_guard.hpp"
// #include "armor_solver/solveYawPnP.hpp"
#include "armor_solver/armor_yaw_solver.hpp"
#include "rm_interfaces/msg/armors.hpp"
#include "rm_interfaces/msg/ballistic_debug.hpp"
#include "rm_interfaces/msg/measurement.hpp"
#include "rm_interfaces/msg/serial_receive_data.hpp"
#include "rm_interfaces/msg/target.hpp"
#include "rm_interfaces/srv/set_mode.hpp"
#include "rm_utils/heartbeat.hpp"
#include "rm_utils/logger/log.hpp"
#include "rm_utils/vision_state_machine.hpp"

namespace qd::auto_aim {
class ArmorSolverNode: public rclcpp::Node {
public:
    explicit ArmorSolverNode(const rclcpp::NodeOptions& options);
    ~ArmorSolverNode() override;

private:
    // 同一组件容器内只允许一个解算器实例，避免重复加载产生两路互相冲突的云台指令。
    struct InstanceGuard {
        InstanceGuard();
        ~InstanceGuard();
        InstanceGuard(const InstanceGuard&) = delete;
        InstanceGuard& operator=(const InstanceGuard&) = delete;
    };

    InstanceGuard instance_guard_;

    struct ResultImageTask {
        std_msgs::msg::Header header;
        cv::Mat image;
        std::vector<rm_interfaces::msg::Armor> reprojected_armors;
    };

    void armorFrameWorkerLoop();
    bool processArmors(
        const rm_interfaces::msg::Armors::SharedPtr& armors_ptr,
        const sensor_msgs::msg::CameraInfo& camera_info,
        std::vector<rm_interfaces::msg::Armor>& reprojected_armors
    );
    void serialCallback(const rm_interfaces::msg::SerialReceiveData::ConstSharedPtr serial_data);
    void publishArmors(rm_interfaces::msg::Armors&& armors_msg);
    void publishTrackingDebug(uint8_t aim_mode = Tracker::TrackingDebug::NO_SOLUTION);
    std::vector<rm_interfaces::msg::Armor> getReprojectedArmors();
    void drawArmors(
        cv::Mat& img,
        const std::vector<rm_interfaces::msg::Armor>& armors,
        const std::vector<rm_interfaces::msg::Armor>& reprojected_armors,
        bool is_rgb
    );
    void resultImagePublishLoop();
    void publishResultImage(ResultImageTask result_image_task);

    void initMarkers() noexcept;
    void init_ArmorStateEKF();

    void publishMarkers(
        const rm_interfaces::msg::Target& target_msg,
        const rm_interfaces::msg::GimbalCmd& gimbal_cmd
    ) noexcept;

    // 丢失目标时保持当前电控反馈角度，避免无目标帧造成回零指令。
    void holdCurrentGimbalCommand(rm_interfaces::msg::GimbalCmd& command) noexcept;

    void setModeCallback(
        const std::shared_ptr<rm_interfaces::srv::SetMode::Request> request,
        std::shared_ptr<rm_interfaces::srv::SetMode::Response> response
    );

    bool debug_mode_;

    // Heartbeat
    HeartBeatPublisher::SharedPtr heartbeat_;

    // The time when the last message was received
    rclcpp::Time last_time_;
    double dt_;
    double filter_reset_dt_thres_;
    double input_timeout_;
    double feedback_timeout_;
    FireAdviceGuard fire_guard_;
    // 由 solver_state_mutex_ 保护；使用单调时钟检测断流，不受 ROS 时间跳变影响。
    std::optional<std::chrono::steady_clock::time_point> last_input_time_;

    // Armor tracker
    double q_pos_v_, q_orientation_yaw_v_;

    double q_armor_x_, q_armor_v_;
    double r_armor_yaw_, r_armor_pitch_, r_armor_dis_;

    double lost_time_thres_;
    std::unique_ptr<Tracker> tracker_;

    // Armor Solver
    std::unique_ptr<Solver> solver_;

    // Armor Yaw Solver
    std::unique_ptr<SolveYawPnP> solveYawPnP_;

    std::string target_frame_;
    std::string gimble_frame_;
    std::shared_ptr<tf2_ros::Buffer> tf2_buffer_;
    std::shared_ptr<tf2_ros::TransformListener> tf2_listener_;
    rm_interfaces::msg::Target armor_target_;

    // Measurement publisher
    rclcpp::Publisher<rm_interfaces::msg::Measurement>::SharedPtr measure_pub_;

    // Publisher
    rclcpp::Publisher<rm_interfaces::msg::Armors>::SharedPtr armors_pub_;
    rclcpp::Publisher<rm_interfaces::msg::Target>::SharedPtr target_pub_;
    rclcpp::Publisher<Tracker::TrackingDebug>::SharedPtr tracking_debug_pub_;
    rclcpp::Publisher<rm_interfaces::msg::SolverDebug>::SharedPtr solver_debug_pub_;
    std::chrono::steady_clock::time_point next_solver_debug_{};
    uint8_t last_debug_aim_mode_ = Tracker::TrackingDebug::NO_SOLUTION;
    rclcpp::Publisher<rm_interfaces::msg::GimbalCmd>::SharedPtr gimbal_pub_;
    rclcpp::Publisher<rm_interfaces::msg::BallisticDebug>::SharedPtr ballistic_debug_pub_;
    image_transport::Publisher result_img_pub_;

    // 结果图只用于显示，不参与识别和解算。单独限制显示频率并缩放，避免
    // 全分辨率 JPEG 编码占满小电脑，同时保持相机和识别链路的原始帧率。
    double result_image_scale_ { 0.5 };
    std::chrono::nanoseconds result_image_interval_ { 0 };
    std::chrono::steady_clock::time_point next_result_image_ {};

    // for pub img thread
    std::thread armor_frame_worker_thread_;
    std::thread result_image_publish_thread_;
    std::mutex result_image_mutex_;
    std::condition_variable result_image_cv_;
    std::optional<ResultImageTask> pending_result_image_task_;
    std::atomic<bool> should_stop_armor_frame_worker_ { false };
    std::atomic<bool> should_stop_result_image_publish_ { false };

    rclcpp::TimerBase::SharedPtr pub_timer_;
    void timerCallback();

    // Subscriber
    rclcpp::Subscription<rm_interfaces::msg::SerialReceiveData>::SharedPtr serial_receive_data_sub_;

    // Enable/Disable Armor Solver
    bool enable_;
    bool enable_YawPnP;

    rclcpp::Service<rm_interfaces::srv::SetMode>::SharedPtr set_mode_srv_;

    // Visualization marker publisher
    visualization_msgs::msg::Marker position_marker_;
    visualization_msgs::msg::Marker linear_v_marker_;
    visualization_msgs::msg::Marker angular_v_marker_;
    visualization_msgs::msg::Marker trajectory_marker_;
    visualization_msgs::msg::Marker armors_marker_;
    visualization_msgs::msg::Marker selection_marker_;
    visualization_msgs::msg::Marker armor_position_marker_;
    visualization_msgs::msg::Marker armor_linear_v_marker_;
    rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr marker_pub_;

    double max_armor_distance_ = 10.0;

    // 状态机
    qd::utils::VisionStateMachine& state_machine_;
    std::mutex solver_state_mutex_;

    // 缓存上一次刷给 SolveYawPnP 的相机内参，避免每帧都做 cv::Mat::clone() 与 set_camera_params。
    std::array<double, 9> last_camera_k_ {};
    std::vector<double> last_camera_d_;
    bool camera_params_cached_ { false };

    // 当 CameraInfo 的 k/d 相对缓存变化时，刷新缓存并把内参喂给 SolveYawPnP。
    void updateSolveYawPnPCameraIfChanged(const sensor_msgs::msg::CameraInfo& camera_info);
};

} // namespace qd::auto_aim

#endif // ARMOR_SOLVER_SOLVER_NODE_HPP_

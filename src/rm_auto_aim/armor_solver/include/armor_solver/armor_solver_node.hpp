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
#include <condition_variable>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <vector>
// project
#include "armor_solver/accuracy_manager.hpp"
#include "armor_solver/armor_solver.hpp"
#include "armor_solver/armor_tracker.hpp"
// #include "armor_solver/solveYawPnP.hpp"
#include "armor_solver/armor_yaw_solver.hpp"
#include "armor_solver/heat_manager.hpp"
#include "armor_solver/tracking_monitor.hpp"
#include "armor_solver/vision_delay_monitor.hpp"
#include "rm_interfaces/msg/armors.hpp"
#include "rm_interfaces/msg/ekf_debug.hpp"
#include "rm_interfaces/msg/measurement.hpp"
#include "rm_interfaces/msg/serial_receive_data.hpp"
#include "rm_interfaces/msg/solver_debug.hpp"
#include "rm_interfaces/msg/target.hpp"
#include "rm_interfaces/msg/tracking_debug.hpp"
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
    struct ResultImageTask {
        std_msgs::msg::Header header;
        cv::Mat image;
        std::vector<rm_interfaces::msg::Armor> reprojected_armors;
    };

    void armorFrameWorkerLoop();
    /**
     * @brief 将检测结果变换到目标系并更新跟踪缓存，同步记录该帧耗时。
     * @param armors_msg 输入相机系检测结果，成功后包含目标系装甲板。
     * @param frame 与结果对应的共享帧，读取相机内参和序号。
     * @param reprojected_armors 本帧预览用的空输出容器，传入 nullptr 时跳过重投影。
     * @param processing 输入取帧时刻，输出各阶段耗时和缓存完成状态。
     * @return 成功更新目标缓存时为 true，变换失败时保留上一帧及其计时。
     */
    bool processArmors(
        const rm_interfaces::msg::Armors::SharedPtr& armors_msg,
        const utils::ArmorFrame& frame,
        std::vector<rm_interfaces::msg::Armor>* reprojected_armors,
        FrameProcessing& processing
    );
    void serialCallback(const rm_interfaces::msg::SerialReceiveData::ConstSharedPtr serial_data);
    void publishArmors(rm_interfaces::msg::Armors&& armors_msg);

    /**
     * @brief 发布当前图像帧内每一次整车 EKF 更新的诊断记录。
     * @param header 当前装甲板观测的时间戳和坐标系。
     */
    void publishEkfUpdateDebug(const std_msgs::msg::Header& header);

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
    /** @brief 初始化整车 EKF 及其过程和观测噪声模型。 */
    void init_robot_ekf();

    void publishMarkers(
        const rm_interfaces::msg::Target& target_msg,
        const rm_interfaces::msg::GimbalCmd& gimbal_cmd
    ) noexcept;

    void setModeCallback(
        const std::shared_ptr<rm_interfaces::srv::SetMode::Request> request,
        std::shared_ptr<rm_interfaces::srv::SetMode::Response> response
    );

    // Heartbeat
    HeartBeatPublisher::SharedPtr heartbeat_;

    // The time when the last message was received
    rclcpp::Time last_time_;
    double dt_;
    double filter_reset_dt_thres_;

    // Armor tracker
    double q_pos_v_, q_orientation_yaw_v_;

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
    // 与 armor_target_ 受同一把锁保护，允许多条指令引用同一帧。
    std::uint64_t target_frame_sequence_ = 0;
    std::int64_t vision_start_ns_ = 0;
    std::int64_t target_ready_ns_ = 0;
    VisionDelayMonitor vision_delay_monitor_;
    rclcpp::Publisher<rm_interfaces::msg::VisionDelay>::SharedPtr vision_delay_pub_;

    // Measurement publisher
    rclcpp::Publisher<rm_interfaces::msg::Measurement>::SharedPtr measure_pub_;
    rclcpp::Publisher<rm_interfaces::msg::EkfDebug>::SharedPtr ekf_update_debug_pub_;

    // Publisher
    rclcpp::Publisher<rm_interfaces::msg::Armors>::SharedPtr armors_pub_;
    rclcpp::Publisher<rm_interfaces::msg::Target>::SharedPtr target_pub_;
    rclcpp::Publisher<rm_interfaces::msg::GimbalCmd>::SharedPtr gimbal_pub_;
    /**
     * @brief 为在线可调的监测参数声明闭区间约束。
     * @param name ROS 参数名。
     * @param value 默认值，单位与上下界一致。
     * @param low 最小允许值。
     * @param high 最大允许值。
     */
    void declare_bounded(const char* name, double value, double low, double high);
    /** @brief 声明全局瞄准误差参数、跟踪曲线话题和断流检查定时器。 */
    void init_accuracy_monitor();
    /** @brief 刷新双轴 RMS 参数并清除超时样本。 */
    void refresh_accuracy_monitor();
    /** @brief 在状态锁内清除对齐历史、待处理反馈和调速状态。 */
    void reset_tracking_monitor();
    /** @brief 在状态锁内对齐反馈，发布跟踪曲线并更新 RMS。 */
    void publish_aligned_feedback();

    AccuracyManager accuracy_manager_;
    AccuracyConfig accuracy_config_;
    bool accuracy_active_ = false;
    bool accuracy_debug_ = false;
    bool control_feed_rate_ = false;
    const char* accuracy_status_ = "no_reference";
    rclcpp::TimerBase::SharedPtr accuracy_timer_;
    rclcpp::Publisher<rm_interfaces::msg::TrackingDebug>::SharedPtr track_pub_;

    /** @brief 初始化热量限速参数和刷新定时器。 */
    void init_heat_monitor();
    /** @brief 定时刷新热量参数、反馈状态和统计窗口。 */
    void refresh_heat_monitor();
    /**
     * @brief 按对齐误差请求拨弹速度，再应用热量限制。
     * @param cmd 待发布指令，写入最终速度，热量不足时撤销开火建议。
     * @note 持有解算状态锁并处理完本次就绪反馈后调用。
     */
    void update_feed_rate(rm_interfaces::msg::GimbalCmd& cmd);

    /**
     * @brief 按本次最终指令及关联的反馈、热量状态发布综合调试快照。
     * @param cmd 热量处理后的最终指令。
     * @param requested 热量处理前的请求速度，发/s。
     * @param planned_fire 热量处理前的开火建议。
     * @param heat 与指令同一决策时刻的热量状态。
     * @note 调用方持有解算状态锁。
     */
    void publish_solver_debug(
        const rm_interfaces::msg::GimbalCmd& cmd,
        uint8_t requested,
        bool planned_fire,
        const HeatState& heat
    );

    HeatManager heat_manager_;
    HeatConfig heat_config_;
    bool heat_enabled_ = false;
    bool heat_debug_ = false;
    rclcpp::TimerBase::SharedPtr heat_timer_;
    TrackingMonitor tracking_monitor_;
    rclcpp::Publisher<rm_interfaces::msg::SolverDebug>::SharedPtr debug_pub_;
    bool result_img_enabled_ = false;
    image_transport::Publisher result_img_pub_;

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

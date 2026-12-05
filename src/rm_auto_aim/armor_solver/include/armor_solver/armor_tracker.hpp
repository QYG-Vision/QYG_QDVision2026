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

#ifndef ARMOR_SOLVER_TRACKER_HPP_
#define ARMOR_SOLVER_TRACKER_HPP_

// std
#include <deque>
#include <memory>
#include <string>
#include <vector>
// ros2
#include <geometry_msgs/msg/point.hpp>
#include <geometry_msgs/msg/quaternion.hpp>
#include <geometry_msgs/msg/vector3.hpp>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/convert.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
// third party
#include <Eigen/Eigen>
// project
#include "armor_solver/motion_model.hpp"
#include "rm_interfaces/msg/armors.hpp"
#include "rm_interfaces/msg/target.hpp"
#include "rm_utils/math/extended_kalman_filter.hpp"
#include "rm_utils/math/utils.hpp"
#include "rm_utils/vision_state_machine.hpp"
#include <rm_utils/math/math.hpp>

namespace qd::auto_aim {

constexpr double OUTPOST_SPEED = 0.8 * M_PI;
constexpr double OUTPOST_RADIUS = 553. / 2. * 1e-3; // 553mm 直径
constexpr double MAX_AREA_RATIO = 0.7; // 最大面积比

enum ArmorsNum { NORMAL_4 = 4, BALANCE_2 = 2, OUTPOST_3 = 3 };

/**
 * @brief 记录一次整车 EKF 观测更新前后的诊断数据。
 * @note 双板帧会产生两条记录，后一条记录的先验状态包含前一次更新的结果。
 */
struct EkfUpdateDebugRecord {
    int frame_board_count = 0;
    int accepted_update_count = 0;
    int update_index = 0;
    int armor_index = 0;
    int best_offset = -1;

    Eigen::VectorXd prior_state;
    Eigen::Vector3d measurement_armor_position = Eigen::Vector3d::Zero();
    double measurement_yaw = 0.0;
    double raw_pnp_yaw = 0.0;
    double optimized_yaw = 0.0;
    Eigen::Vector3d predicted_armor_position = Eigen::Vector3d::Zero();
    double predicted_armor_yaw = 0.0;
    Eigen::Vector4d innovation = Eigen::Vector4d::Zero();
    double mahalanobis = 0.0;
    double nis = 0.0;
    Eigen::VectorXd posterior_state;
};

class Tracker {
public:
    Tracker(double max_match_distance, double max_match_yaw);

    using Armors = rm_interfaces::msg::Armors;
    using Armor = rm_interfaces::msg::Armor;

    void init(const Armors::SharedPtr& armors_msg) noexcept;

    /**
     * @brief 撤销当前跟踪并清零连续检测/丢失计数，下一次观测重新初始化滤波器。
     * @note 调用方须持有解算状态锁；旧滤波状态在 LOST 期间不得用于生成有效输出。
     */
    void reset() noexcept;

    /**
     * @brief 将运动状态推进到本帧时刻，并使用匹配的装甲板观测校正。
     * @param armors_msg 跟踪坐标系下的当前帧观测；列表为空时仅预测并更新丢失状态。
     * @param raw_pnp_yaws 与 armors_msg 顺序一致、进入 yaw 优化前的目标坐标系 yaw。
     * @note 调用前须将两个 EKF 的预测时间间隔设为相邻图像的实际时间差。
     */
    void update(
        const Armors::SharedPtr& armors_msg,
        const std::vector<double>& raw_pnp_yaws = {}
    ) noexcept;

    /**
     * @brief 检查最近一次更新是否匹配到本帧真实观测。
     * @return 本帧观测可与 tracked_armor 一起发布时为 true，纯预测帧为 false。
     */
    bool has_measurement() const noexcept {
        return has_measurement_;
    }

    TrackerState tracker_state;

    std::unique_ptr<RobotStateEKF> ekf;
    std::unique_ptr<ArmorStateEKF> ekf_point;

    int tracking_thres; // frame
    int lost_thres; // second

    Armor tracked_armor;
    std::string tracked_id;
    ArmorsNum tracked_armors_num;
    Eigen::VectorXd measurement;
    Eigen::VectorXd target_state;
    Eigen::VectorXd armor_state;

    // 从状态量推导的装甲板参数（每次 update 后重新计算）
    std::vector<double> dz_list_;
    std::vector<double> radius_list_;

    double choose_yaw_diff;
    double choose_position_diff;

    // 单板帧整车观测协方差倍率；1 表示沿用基础噪声。
    double single_armor_r_scale = 4.0;
    double observation_r_scale = 1.0;

    bool collect_ekf_update_debug = false;
    // 当前帧每一次整车 EKF 更新的诊断记录；下一帧 update 开始时清空。
    std::vector<EkfUpdateDebugRecord> ekf_update_debug_records;

private:
    void initEKF(const Armor& a) noexcept;

    void updateArmorStateEKF(const Armors::SharedPtr& armors_msg) noexcept;

    void computeArmorParams() noexcept;

    double orientationToYaw(const geometry_msgs::msg::Quaternion& q) noexcept;

    void updateTracker(bool matched) noexcept;

    double max_match_distance_;
    double max_match_yaw_diff_;

    int detect_count_;
    int lost_count_;
    bool has_measurement_ = false;

    // 状态机
    qd::utils::VisionStateMachine& state_machine_;
};

} // namespace qd::auto_aim

#endif // ARMOR_SOLVER_ARMOR_TRACKER_HPP_

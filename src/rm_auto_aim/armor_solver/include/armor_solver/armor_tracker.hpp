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

enum ArmorsNum { NORMAL_4 = 4, BALANCE_2 = 2, OUTPOST_3 = 3 };

/**
 * @brief 记录一次整车 EKF 观测更新前后的诊断数据。
 * @note 双板联合更新共享先验和后验，几何恢复不产生常规更新记录。
 */
struct EkfUpdateDebugRecord {
    int frame_board_count = 0;
    int accepted_update_count = 0;
    int update_index = 0;
    int armor_index = 0;
    int best_offset = -1;

    Eigen::VectorXd prior_state;
    double measurement_yaw = 0.0;
    double raw_pnp_yaw = 0.0;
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
     * @brief 将运动状态推进到本帧时刻，并使用匹配的装甲板观测校正。
     * @param armors_msg 跟踪坐标系下的当前帧观测；列表为空时仅预测并更新丢失状态。
     * @param raw_pnp_yaws 与 armors_msg 顺序一致、进入 yaw 优化前的目标坐标系 yaw。
     * @note 调用前须将 EKF 的预测时间间隔设为相邻图像的实际时间差。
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

    int tracking_thres; // frame
    int lost_thres; // second

    Armor tracked_armor;
    std::string tracked_id;
    ArmorsNum tracked_armors_num;
    Eigen::VectorXd measurement;
    Eigen::VectorXd target_state;

    // 从状态量推导的装甲板参数（每次 update 后重新计算）
    std::vector<double> dz_list_;
    std::vector<double> radius_list_;

    double choose_yaw_diff;

    // 单板帧整车观测协方差倍率；1 表示沿用基础噪声。
    double single_armor_r_scale = 4.0;
    double observation_r_scale = 1.0;

    bool collect_ekf_update_debug = false;
    bool geometry_recovered = false;
    // 当前帧每一次整车 EKF 更新的诊断记录；下一帧 update 开始时清空。
    std::vector<EkfUpdateDebugRecord> ekf_update_debug_records;

private:
    struct GeometrySample {
        double time;
        Eigen::Vector3d center;
        double yaw;
    };
    std::deque<GeometrySample> geometry_history_;
    struct ShapeMemory {
        // 偶数板半径、奇数板半径、奇数板相对偶数板的高度差，单位 m。
        Eigen::Vector3d dimensions = Eigen::Vector3d::Zero();
        double mean_height = 0.0;
        double last_time = 0.0;
        int samples = 0;
        int conflicts = 0;
        bool locked = false;
    };
    ShapeMemory shape_;
    bool hold_update_ = false;

    /**
     * @brief 用相邻板的位置差学习中心对称结构，仅接受连续一致的观测。
     * @param dimensions 两组半径与有符号高度差，单位 m。
     * @param height 两板在跟踪坐标系下的平均高度，单位 m。
     * @param time 图像时间，单位 s。
     */
    void learn_shape(const Eigen::Vector3d& dimensions, double height, double time);

    /**
     * @brief 提交更新前独立检查双板几何，必要时暂停错误关联或恢复运动状态。
     * @param frame 当前跟踪坐标系图像帧，时间取自消息头。
     * @param pair_offset 正常联合匹配的第一块板位，-1 表示没有联合匹配。
     * @param rejected 两块同号板均未通过正常关联。
     * @return 成功替换本帧 EKF 运动状态时返回 true。
     */
    bool update_geometry(const Armors& frame, int pair_offset, bool rejected);

    void initEKF(const Armor& a) noexcept;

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

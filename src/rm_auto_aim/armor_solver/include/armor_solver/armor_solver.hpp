// Created by Chengfu Zou
// Maintained by Chengfu Zou, Labor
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

#ifndef ARMOR_SOLVER_SOLVER_HPP_
#define ARMOR_SOLVER_SOLVER_HPP_

// std
#include <cstdint>
#include <limits>
#include <memory>
#include <optional>
#include <string>
#include <vector>
// ros2
#include <angles/angles.h>
#include <tf2_ros/buffer.h>

#include <rclcpp/time.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
// 3rd party
#include <Eigen/Dense>
#include <eigen3/Eigen/Core>
#include <utility>
// project
#include "armor_solver/axis_mpc.hpp"
#include "armor_solver/bullet_speed_state.hpp"
#include "armor_solver/fire_tolerance.hpp"
#include "rm_interfaces/msg/gimbal_cmd.hpp"
#include "rm_interfaces/msg/serial_receive_data.hpp"
#include "rm_interfaces/msg/target.hpp"
#include "rm_utils/logger/log.hpp"
#include "rm_utils/math/manual_compensator.hpp"
#include "rm_utils/math/math.hpp"
#include "rm_utils/math/trajectory_compensator.hpp"

namespace qd::auto_aim {

constexpr int N_X = 9;
using State = Eigen::Matrix<double, N_X, 1>; // 用于存放装甲板信息
// state: xc, v_xc, yc, v_yc, za, v_za, orient, v_yaw, r,

/** @brief 保存同一次弹道解算的俯仰角及手动补偿，均向上为正，单位 rad。 */
struct BallisticDebugData {
    double geometric_pitch_rad = 0.0;
    double compensated_pitch_rad = 0.0; // 弹道解算结果，未叠加手动补偿
    bool ballistic_enabled = true;
    bool ballistic_success = false;
    double pitch_offset_rad = 0.0;
};

/** @brief 保留当前规划窗口和两轴求解结果，供解算器内部诊断。 */
struct MpcDebugData {
    std::int64_t generated_ns = 0; // 本轮规划生成时刻，ROS 时间
    std::int64_t image_ns = 0;     // 输入目标的图像时刻，ROS 时间
    std::string frame_id;
    bool tracking = false;
    std::string id;
    double target_yaw = 0.0; // rad
    double target_wz = 0.0;  // rad/s
    bool valid = false;
    std::string status;

    double dt = 0.0; // 采样间隔，s
    int mid = 0;     // 输出采样点下标
    int plate = -1;  // 中点板位，-1 表示未选中
    int eval_plate = -1; // 独立期望角的板位，不受额外前移影响
    FireTolerance tolerance {}; // 与 exp 同时刻、同板
    double future_facing_rad = std::numeric_limits<double>::quiet_NaN();
    double ref_yaw = 0.0;
    double ref_pitch = 0.0;

    // 各采样点相对预测命中时刻的偏移（s）、板位和参考角（rad，pitch 向下为正）。
    std::vector<double> offsets;
    std::vector<int> plates;
    std::vector<double> yaw_refs;
    std::vector<double> pitch_refs;
    AxisMpc::DebugData yaw; // 输出和轨迹已加回 yaw 原点
    AxisMpc::DebugData pitch;
};

struct ShootParam {
    double bullet_speed = 0.;
    double pitch_angle = 0.;
    Eigen::Vector3d aim_xyz =
        Eigen::Vector3d::Zero(); // z 改成 pitch_angle 算出的，其他同 target_xyz
    Eigen::Vector3d target_xyz = Eigen::Vector3d::Zero();
    double geometric_pitch_rad = 0.;
    bool ballistic_success = false;
};

struct AimResult {
    YpdCoord aim_ypd;
    std::optional<BallisticDebugData> ballistic_debug;
};

// ros消息转换类
struct RosTarget {
public:
    /**
     * @brief 将 ROS 目标消息复制为解算器内部状态。
     * @param target_msg 只读目标消息，位置和速度沿用消息中的坐标系及单位。
     */
    explicit RosTarget(const rm_interfaces::msg::Target& target_msg) {
        tracking_ = target_msg.tracking;
        id_ = target_msg.id;
        armors_num_ = target_msg.armors_num;
        // 整车模型
        center_position_.x() = target_msg.position.x;
        center_position_.y() = target_msg.position.y;
        center_position_.z() = target_msg.position.z;
        center_velocity_.x() = target_msg.velocity.x;
        center_velocity_.y() = target_msg.velocity.y;
        center_velocity_.z() = target_msg.velocity.z;
        yaw_ = target_msg.yaw;
        v_yaw_ = target_msg.v_yaw;
        dz_list_.clear();
        for (const auto& dz: target_msg.dz_list) {
            dz_list_.emplace_back(dz);
        }
        radius_list_.clear();
        for (const auto& r: target_msg.radius_list) {
            radius_list_.emplace_back(r);
        }
    }

    bool tracking_;
    std::string id_;
    int armors_num_;
    // 整车模型
    Eigen::Vector3d center_position_;
    Eigen::Vector3d center_velocity_;
    double yaw_, v_yaw_;
    std::vector<double> dz_list_;
    std::vector<double> radius_list_;
};

// Solver class used to solve the gimbal command from tracked target
class Solver {
public:
    explicit Solver(std::weak_ptr<rclcpp::Node> node);
    // explicit Solver(std::string trajectory_compensator_type, float max_tracking_v_yaw);
    ~Solver() = default;

    // Solve the gimbal command from tracked target
    // Throw: tf2::TransformException if the transform from "odom" to "gimbal_link" is not available
    rm_interfaces::msg::GimbalCmd solve(
        rm_interfaces::msg::Target& target_msg,
        const rclcpp::Time& current_time,
        std::shared_ptr<tf2_ros::Buffer> tf2_buffer_
    );

    /**
     * @brief 返回当前规划中点的弹道角度和实际使用的手动补偿。
     * @return 向上为正的俯仰角数据（rad），未生成中点时为空。
     * @note 规划被拒绝时仍可能存在中点数据，读取时须与 solve 共用互斥锁。
     */
    std::optional<BallisticDebugData> get_ballistic_debug() const noexcept;

    /**
     * @brief 读取本轮选板参考及两轴求解诊断，包含被拒绝的规划。
     * @return 本实例持有的诊断引用，下次 solve 时覆盖。
     * @note 调用方须与 solve 共用 solver_state_mutex_。
     */
    const MpcDebugData& get_mpc_debug() const noexcept;

    /**
     * @brief 接收一条新的弹速样本并更新弹道模型。
     * @param raw_bullet_speed 电控上报的弹速，单位米每秒。
     * @note 调用方须与 solve() 共用 solver_state_mutex_ 保护求解器状态。
     */
    void update_bullet_speed(double raw_bullet_speed);

    /**
     * @brief 缓存 V2 姿态/角速度及其采样时间，供规划误差诊断。
     * @param feedback odom 中的绝对姿态及姿态角速度，rad、rad/s，Pitch 向下为正。
     * @note 与 solve() 共用 solver_state_mutex_。
     */
    void update_feedback(const rm_interfaces::msg::SerialReceiveData& feedback);

    // 可视化用的
    std::vector<std::pair<double, double>> getTrajectory() const noexcept;

private:
    /**
     * @brief 按济瞄最近板规则生成整车参考并求解两轴 MPC。
     * @param target 当前跟踪目标，包含坐标系和采样时间。
     * @param now 本轮求解的 ROS 时间。
     * @param command 写入同一规划时刻的角度、速度、加速度及有效位。
     * @return 弹道有效且两轴结果有限时返回 true，与济瞄一样不强制收敛。
     */
    bool plan_mpc(const rm_interfaces::msg::Target& target,
                  const rclcpp::Time& now, rm_interfaces::msg::GimbalCmd& command);
    std::unique_ptr<AxisMpc> yaw_mpc_;
    std::unique_ptr<AxisMpc> pitch_mpc_;
    AxisMpc::Config mpc_config_;
    MpcDebugData mpc_debug_;
    std::optional<rm_interfaces::msg::SerialReceiveData> feedback_;
    FireToleranceConfig fire_config_;
    double execution_delay_s_ = 0.0; // PC 串口提交至出膛，仅用于未来板姿态预测

    /**
     * @brief 保存独立评价角、容差及同板未来面对角。
     * @param command 当前帧指令，写入独立期望角，pitch 向下为正。
     * @param impact 评价角的预测到达板。
     * @param initial 同一块板在图像时刻的状态。
     * @param base_delay 图像采集至 PC 预计提交指令的时间，s。
     * @param center 本次中心解算，含未经手动修正的仰角。
     * @param size 有效板面宽高，m。
     */
    void evaluate_plate(
        rm_interfaces::msg::GimbalCmd& command,
        const State& impact,
        const State& initial,
        double base_delay,
        const AimResult& center,
        PlateSize size
    );

    std::unique_ptr<TrajectoryCompensator> trajectory_compensator_;
    std::unique_ptr<ManualCompensator> manual_compensator_;
    std::weak_ptr<rclcpp::Node> node_;
    std::string gimble_frame_;

private:

    double get_ballistic_flying_time(const Eigen::Vector3d& target_pos);
    State solve_impact_state(const State& state, double base_delay);
    double get_bullet_speed();

    std::vector<State> get_armors_state(const RosTarget& target_msg);

    ShootParam target_pos_to_shoot_param(const Eigen::Vector3d& target_pos);

    State state_predict(const State& state, double dt);

    Eigen::Vector3d state_to_armor_pos(const State& state);

    YpdCoord xyz_to_ypd(const Eigen::Vector3d& xyz);

    /**
     * @brief 计算目标瞄准角并记录同一次解算的弹道角度与手动补偿。
     * @param xyz 目标在 odom 坐标系中的位置，单位 m。
     * @return 已叠加手动补偿的瞄准角和分项诊断，俯仰角向上为正，单位 rad。
     */
    AimResult target_pos_to_aim_ypd(const Eigen::Vector3d& xyz);

private:
    Eigen::Vector3d gimbal_rpy_; // 当前云台姿态

    BulletSpeedState bullet_speed_state_;

    double predict2send_delay_;
    double additional_prediction_time;

    bool use_ballistic_compensation_ = true;
    std::optional<BallisticDebugData> ballistic_debug_;
};

} // namespace qd::auto_aim
#endif // ARMOR_SOLVER_SOLVER_HPP_

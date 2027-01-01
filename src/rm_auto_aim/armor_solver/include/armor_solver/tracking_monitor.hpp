#ifndef ARMOR_SOLVER_TRACKING_MONITOR_HPP_
#define ARMOR_SOLVER_TRACKING_MONITOR_HPP_

#include <chrono>
#include <cstdint>
#include <deque>
#include <limits>
#include <optional>
#include <string>

#include "armor_solver/fire_tolerance.hpp"
#include "rm_interfaces/msg/gimbal_cmd.hpp"
#include "rm_interfaces/msg/serial_receive_data.hpp"
#include "std_msgs/msg/header.hpp"

namespace qd::auto_aim {

/** @brief 按反馈采样时间对齐历史规划，供瞬时容差判定和跟踪诊断使用。 */
class TrackingMonitor {
public:
    using Time = std::chrono::steady_clock::time_point;

    /** @brief MPC 中点参考、独立评价容差（rad）及两条参考各自的板位。 */
    struct Reference {
        double yaw;
        double pitch;
        int32_t plate;
        int32_t eval_plate;
        FireTolerance tolerance {};

        /**
         * @brief 检查规划和评价板位各自的连续性。
         * @param other 另一个规划时刻的两条参考。
         * @return 两条参考各自的板位均未变化时返回 true。
         */
        bool same_plates(const Reference& other) const {
            return plate == other.plate && eval_plate == other.eval_plate;
        }

        /**
         * @brief 检查反馈能否用于同一段参考。
         * @param other 相邻时刻的参考。
         * @return 板位和容差有效性都未变化时返回 true。
         */
        bool same_segment(const Reference& other) const {
            return same_plates(other) && tolerance.valid() == other.tolerance.valid();
        }
    };

    /** @brief 同一采样时刻的单轴角度及其误差，内部全部使用 rad。 */
    struct Axis {
        double ref = 0.0;
        double mpc_ref = 0.0;
        double plan = 0.0;
        double actual = 0.0;
        double plan_err = 0.0;
        double track_err = 0.0;
        double err = 0.0;
    };

    struct Result {
        std_msgs::msg::Header header;
        std::string id;
        int32_t plate = -1;
        double distance_m = std::numeric_limits<double>::quiet_NaN();
        double gap_ms = 0.0;
        Axis yaw;
        Axis pitch;
        FireTolerance tolerance {};
        bool new_segment = false;
        Time received {};
    };

    /** @brief 在停止跟踪或姿态失效时清空历史。 */
    void reset();

    /**
     * @brief 保存已发布规划的中点，时间倒退、目标变化或轨迹中断时重新开始。
     * @param command 规划参考，时间为输出应到达的时刻，角度单位 rad。
     * @param reference 原始 MPC 参考、选板信息和评价容差。容差无效时仍保留角度诊断。
     * @return 当前规划与之前的规划连续时返回 true，返回 false 时外部反馈也应重置。
     * @note 与反馈处理共用节点的状态锁。
     */
    bool record(const rm_interfaces::msg::GimbalCmd& command, const Reference& reference);

    /**
     * @brief 获取最新规划所在的连续区间起点，切板或容差有效性变化时更新。
     * @return ROS 时间，单位 ns，无规划时为 0。
     */
    int64_t armor_start_ns() const {
        return plans_.empty() ? 0 : plans_.back().segment_start_ns;
    }

    /**
     * @brief 将当前连续选板段内的对齐结果转换成双时钟评价样本。
     * @param aligned 上一次反馈对齐结果。
     * @param decision_ns 当前 ROS 时间，ns。
     * @param received_now 当前本机单调时间。
     * @return 当前段样本。目标、坐标系、板位、时间段不符时为空。
     */
    std::optional<FireSample>
    fire_sample(const Result& aligned, int64_t decision_ns, Time received_now) const;

    /**
     * @brief 保存待对齐的反馈，允许反馈短暂领先最新规划，最多提前 20 ms。
     * @param feedback 含同步采样时间的姿态反馈。
     * @param received 本机首次接收时刻，排队不会刷新此时间。
     */
    void enqueue(const rm_interfaces::msg::SerialReceiveData& feedback, Time received);

    /**
     * @brief 判断队首反馈是否已等到覆盖采样时刻的规划。
     * @return 可以尝试对齐时返回 true。
     */
    bool has_ready_feedback() const;

    /**
     * @brief 在收到反馈或补齐新规划后取出下一个可对齐样本。
     * @return 对齐结果，没有就绪的有效反馈时为空。
     */
    std::optional<Result> next();

    /**
     * @brief 对齐同坐标系下的实际反馈、规划和独立评价。
     * @param feedback 带同步采样时间的云台反馈，角度单位 rad。
     * @return 对齐后的瞬时角差、距离和容差。两条参考异板或任一端容差无效时仅保留诊断。
     * @note 不向历史区间外推，不跨切板时刻插值，不重复计入同一反馈。
     */
    std::optional<Result> observe(const rm_interfaces::msg::SerialReceiveData& feedback);

private:
    struct Plan {
        int64_t stamp;
        int64_t segment_start_ns;
        double yaw, pitch, ref_yaw, ref_pitch;
        double distance_m;
        Reference mpc;
    };
    struct Pending {
        rm_interfaces::msg::SerialReceiveData feedback;
        Time received;
    };
    std::string target_id_;
    std::string frame_id_;
    std::deque<Plan> plans_;
    std::deque<Pending> pending_;
    int64_t last_stamp_ = 0;
    uint32_t last_mcu_ = 0;
};
} // namespace qd::auto_aim
#endif

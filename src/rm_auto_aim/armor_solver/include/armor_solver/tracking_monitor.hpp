#ifndef ARMOR_SOLVER_TRACKING_MONITOR_HPP_
#define ARMOR_SOLVER_TRACKING_MONITOR_HPP_

#include <array>
#include <chrono>
#include <cstdint>
#include <deque>
#include <limits>
#include <optional>
#include <string>

#include "rm_interfaces/msg/gimbal_cmd.hpp"
#include "rm_interfaces/msg/serial_receive_data.hpp"
#include "std_msgs/msg/header.hpp"

namespace qd::auto_aim {

/** @brief 按反馈采样时间对齐历史规划，供开火判断和跟踪诊断使用。 */
class TrackingMonitor {
public:
    using Time = std::chrono::steady_clock::time_point;

    /** @brief MPC 中点参考（rad）及规划和独立评价各自选中的板位。 */
    struct Reference {
        double yaw;
        double pitch;
        int32_t plate;
        int32_t eval_plate;

        /**
         * @brief 检查规划和评价板位各自的连续性。
         * @param other 另一个规划时刻的两条参考。
         * @return 两条参考各自的板位均未变化时返回 true。
         */
        bool same_segment(const Reference& other) const {
            return plate == other.plate && eval_plate == other.eval_plate;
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
        double rmse = std::numeric_limits<double>::quiet_NaN();
    };

    struct Result {
        std_msgs::msg::Header header;
        std::string id;
        int32_t plate = -1;
        double distance_m = std::numeric_limits<double>::quiet_NaN();
        double gap_ms = 0.0;
        Axis yaw;
        Axis pitch;
        uint32_t rmse_count = 0;
        double rmse_span_ms = 0.0;
        bool new_segment = false;
        bool evaluation_valid = true; // 两条参考同板且未跨越独立期望的切板时刻
        Time received {};
    };

    /** @brief 在停止跟踪或停止订阅时清空历史。 */
    void reset();

    /**
     * @brief 保存已发布规划的中点，时间倒退、目标变化或轨迹中断时重新开始。
     * @param command 规划参考，时间为输出应到达的时刻，角度单位 rad。
     * @param reference 原始 MPC 参考和选板信息，用于独立计算规划误差。
     * @return 当前规划与之前的规划连续时返回 true，返回 false 时外部窗口也应重置。
     * @note 与反馈处理共用节点的状态锁。
     */
    bool record(const rm_interfaces::msg::GimbalCmd& command, const Reference& reference);

    /**
     * @brief 获取 MPC 连续选板区间的起点，供原有开火联锁检查。
     * @return ROS 时间，单位 ns，无规划时为 0。
     */
    int64_t armor_start_ns() const {
        return armor_start_ns_;
    }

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
     * @param collect_tracking 是否计算两轴总误差的均方根。
     * @return 对齐结果，没有就绪的有效反馈时为空。
     */
    std::optional<Result> next(bool collect_tracking);

    /**
     * @brief 对齐同坐标系下的实际反馈，更新最近一秒的统计。
     * @param feedback 带同步采样时间的云台反馈，角度单位 rad，角速度单位 rad/s。
     * @param collect_tracking 是否同时统计跟踪 RMSE。
     * @return 对齐后的角度误差和距离，rmse_count 大于零时另含跟踪统计。
     * @note 不向历史区间外推，不重复计入同一反馈。
     */
    std::optional<Result>
    observe(const rm_interfaces::msg::SerialReceiveData& feedback, bool collect_tracking = true);

private:
    struct Plan {
        int64_t stamp;
        double yaw, pitch, ref_yaw, ref_pitch;
        double distance_m;
        Reference mpc;
    };
    struct Pending {
        rm_interfaces::msg::SerialReceiveData feedback;
        Time received;
    };
    struct Errors {
        int64_t stamp;
        std::array<double, 2> squared;
    };
    std::string target_id_;
    std::string frame_id_;
    std::deque<Plan> plans_;
    std::deque<Pending> pending_;
    std::deque<Errors> errors_;
    bool new_segment_ = true;
    int64_t armor_start_ns_ = 0;
    std::array<double, 2> sums_ {};
    int64_t last_stamp_ = 0;
    uint32_t last_mcu_ = 0;
};
} // namespace qd::auto_aim
#endif

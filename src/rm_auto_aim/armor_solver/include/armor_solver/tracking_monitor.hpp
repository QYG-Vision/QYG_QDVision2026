#ifndef ARMOR_SOLVER_TRACKING_MONITOR_HPP_
#define ARMOR_SOLVER_TRACKING_MONITOR_HPP_

#include <array>
#include <cstdint>
#include <deque>
#include <optional>
#include <string>

#include "rm_interfaces/msg/gimbal_cmd.hpp"
#include "rm_interfaces/msg/serial_receive_data.hpp"
#include "rm_interfaces/msg/tracking_debug.hpp"
#include "rm_interfaces/msg/tracking_rmse.hpp"

namespace qd::auto_aim {

/** @brief 仅用于诊断，按反馈采样时间对齐历史规划，不回写控制指令。 */
class TrackingMonitor {
public:
    struct Result {
        rm_interfaces::msg::TrackingDebug sample;
        rm_interfaces::msg::TrackingRmse stats;
    };

    /** @brief 在停止跟踪或停止订阅时清空历史。 */
    void reset();

    /**
     * @brief 保存已发布规划的中点，时间倒退、目标变化或轨迹中断时重新开始。
     * @param command 规划参考，时间为输出应到达的时刻，角度单位 rad。
     * @note 与反馈处理共用节点的状态锁。
     */
    void record(const rm_interfaces::msg::GimbalCmd& command);

    /**
     * @brief 对齐同坐标系下的实际反馈，更新最近一秒的统计。
     * @param feedback 带同步采样时间的云台反馈，角度单位 rad，角速度单位 rad/s。
     * @return 瞬时误差和均方根误差，无有效匹配时为空。
     * @note 不向历史区间外推，不重复计入同一反馈。
     */
    std::optional<Result> observe(const rm_interfaces::msg::SerialReceiveData& feedback);

private:
    struct Plan {
        int64_t stamp;
        double yaw, pitch, ref_yaw, ref_pitch, yaw_rate, pitch_rate;
    };
    struct Errors {
        int64_t stamp;
        std::array<double, 8> squared;
    };
    std::string target_id_;
    std::string frame_id_;
    std::deque<Plan> plans_;
    std::deque<Errors> errors_;
    std::array<double, 8> sums_ {};
    int64_t last_stamp_ = 0;
    uint32_t last_mcu_ = 0;
};
} // namespace qd::auto_aim
#endif

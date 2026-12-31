#ifndef ARMOR_SOLVER_DEBUG_CURVES_HPP_
#define ARMOR_SOLVER_DEBUG_CURVES_HPP_

#include "armor_solver/accuracy_manager.hpp"
#include "armor_solver/heat_manager.hpp"
#include "armor_solver/tracking_monitor.hpp"
#include "rm_interfaces/msg/solver_debug.hpp"
#include "rm_interfaces/msg/tracking_debug.hpp"

namespace qd::auto_aim {

/**
 * @brief 将同一反馈时刻的双轴跟踪数据转换为角度制曲线。
 * @param sample 已对齐的跟踪样本，内部角度为 rad。
 * @return 沿用反馈时间和参考系、角度单位为度的消息。
 */
rm_interfaces::msg::TrackingDebug make_tracking_debug(const TrackingMonitor::Result& sample);

/**
 * @brief 写入当前板的瞬时角差、毫米偏差和时间加权统计。
 * @param msg 已填本轮预测距离的快照，有样本时改用对齐距离。
 * @param sample 当前选板区间内未过期的统计，缺失或禁用显示时传空指针。
 */
void fill_accuracy_debug(rm_interfaces::msg::SolverDebug& msg, const AccuracySample* sample);

/**
 * @brief 依次检查规划保护、当前板双轴 RMS 和热量许可。
 * @param tracking 是否已跟踪目标。
 * @param valid 规划参考是否有效。
 * @param planned_fire 规划器的开火建议。
 * @param sample 当前板未过期的误差统计，无样本时传空指针。
 * @param rms_limit_deg 手动设置的双轴 RMS 上限，单位为度，0 表示仅统计。
 * @param missing 缺少有效样本或禁止调速的原因。
 * @param heat 热量判定状态，旁路时传 NORMAL。
 * @return 放行时返回空指针，否则返回首个阻止开火的原因。
 */
const char* fire_block_reason(
    bool tracking,
    bool valid,
    bool planned_fire,
    const AccuracySample* sample,
    double rms_limit_deg,
    const char* missing,
    HeatStatus heat = HeatStatus::NORMAL
);

} // namespace qd::auto_aim
#endif

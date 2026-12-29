#ifndef ARMOR_SOLVER_DEBUG_CURVES_HPP_
#define ARMOR_SOLVER_DEBUG_CURVES_HPP_

#include "armor_solver/accuracy_manager.hpp"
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
 * @brief 写入当前板最新的联锁角差和独立期望角的时间加权统计。
 * @param msg 已填本轮预测距离的快照，有样本时改用对齐距离。
 * @param sample 当前选板区间内未过期的判定，缺失或禁用显示时传空指针。
 */
void fill_accuracy_debug(rm_interfaces::msg::SolverDebug& msg, const AccuracySample* sample);

/**
 * @brief 检查规划保护和当前板最新对齐误差，不等待统计窗口填满。
 * @param tracking 是否已跟踪目标。
 * @param valid 规划参考是否有效。
 * @param planned_fire 规划器的开火建议。
 * @param sample 当前板未过期的对齐样本，无样本时传空指针。
 * @param missing 缺少有效样本的原因。
 * @return 放行时返回空指针，否则返回首个阻止开火的原因。
 */
const char* fire_block_reason(
    bool tracking,
    bool valid,
    bool planned_fire,
    const AccuracySample* sample,
    const char* missing
);

} // namespace qd::auto_aim
#endif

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
 * @brief 在决策快照中写入同一次反馈的误差、偏差、波动和调速目标。
 * @param msg 已填本轮预测距离的快照，有样本时改用对齐距离。
 * @param sample 当前选板区间内未过期的判定，缺失或禁用显示时传空指针。
 */
void fill_accuracy_debug(rm_interfaces::msg::SolverDebug& msg, const AccuracySample* sample);

/**
 * @brief 根据本轮决策的实际先后顺序解释停火或限速原因。
 * @param msg 已填跟踪、最终开火和请求速度的快照。
 * @param valid 本轮规划是否有效。
 * @param planned_fire 应用热量限制前的开火建议。
 * @param heat 本次热量判定状态。
 * @param rate_reason 上游误差调速状态，如预热或等待反馈。
 * @return 可直接用于调试的主要原因标识。
 */
const char* decision_reason(
    const rm_interfaces::msg::SolverDebug& msg,
    bool valid,
    bool planned_fire,
    HeatStatus heat,
    const char* rate_reason
);

} // namespace qd::auto_aim
#endif

#ifndef ARMOR_SOLVER_DEBUG_CURVES_HPP_
#define ARMOR_SOLVER_DEBUG_CURVES_HPP_

#include "armor_solver/fire_tolerance.hpp"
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
 * @brief 写入同一反馈时刻的误差、容差和样本年龄，缺失时留空。
 * @param msg 当前决策快照，角度单位为度。
 * @param sample 与当前板段对齐的最新反馈。
 */
void fill_tolerance_debug(
    rm_interfaces::msg::SolverDebug& msg,
    const std::optional<FireSample>& sample
);

} // namespace qd::auto_aim
#endif

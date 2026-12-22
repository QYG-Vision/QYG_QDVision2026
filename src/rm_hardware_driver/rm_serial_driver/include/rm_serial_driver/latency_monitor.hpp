#pragma once

#include <cstdint>
#include <deque>
#include <optional>
#include <vector>

#include <rclcpp/time.hpp>

#include "rm_interfaces/msg/gimbal_cmd.hpp"
#include "rm_interfaces/msg/latency_debug.hpp"

namespace qd::serial_driver {

/** @brief 统计哨兵指令在 PC 上各阶段的耗时，仅由串口发送回调使用。 */
class LatencyMonitor {
public:
    /**
     * @brief 统计近一秒内从图像时间戳、检测入口、解算开始到提交的均值和 P95。
     * @param command 同一次解算随指令传递的图像和计时数据。
     * @param sent 串口提交成功时的 ROS 时间，用于诊断消息的时间戳。
     * @param sent_steady_ns 同一时刻的本机单调时钟读数，单位 ns。
     * @param serial_start_ns 进入串口发送函数时的本机单调时钟读数，单位 ns，0 表示缺失。
     * @return 当前值和窗口统计，单位 ms。主链路计时无效时无结果，缺失的分段耗时为 NaN。
     * @note 解算与串口节点须在同一台 PC 运行。配置与手动补偿均不参与实测耗时统计。
     */
    std::optional<rm_interfaces::msg::LatencyDebug> record(
        const rm_interfaces::msg::GimbalCmd& command,
        const rclcpp::Time& sent,
        int64_t sent_steady_ns,
        int64_t serial_start_ns = 0
    );

    /** @brief 停止订阅时丢弃窗口，不拼接两段采集。 */
    void reset() { samples_.clear(); }

private:
    struct Sample {
        int64_t sent_ns;
        double solve_to_send;
        double image_to_send;
        double detection_to_send;
    };
    std::deque<Sample> samples_;
    std::vector<double> scratch_;
};

} // namespace qd::serial_driver

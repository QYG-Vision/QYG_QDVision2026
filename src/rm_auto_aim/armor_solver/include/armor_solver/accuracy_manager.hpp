#ifndef ARMOR_SOLVER_ACCURACY_MANAGER_HPP_
#define ARMOR_SOLVER_ACCURACY_MANAGER_HPP_

#include <chrono>
#include <cstdint>
#include <deque>
#include <optional>
#include <string>

#include "rm_interfaces/msg/accuracy_debug.hpp"
#include "rm_interfaces/msg/tracking_debug.hpp"

namespace qd::auto_aim {

struct AccuracyConfig {
    double horizontal_tolerance_mm = 40.0;
    double vertical_tolerance_mm = 20.0;
    double statistics_window_ms = 100.0;
    double feedback_timeout_ms = 50.0;
};

/** @brief 按同一块板的有效反馈等权统计瞄准合格率，并给出拨弹速度。 */
class AccuracyManager {
public:
    using Time = std::chrono::steady_clock::time_point;

    /**
     * @brief 更新全局单边容差和统计时长，参数变化时清空旧窗口。
     * @param config 使用毫米和毫秒的全局配置。
     * @return 配置合法时返回 true，非法配置不生效。
     */
    bool configure(const AccuracyConfig& config);

    /** @brief 丢弃历史样本，保留当前配置。 */
    void reset();

    /**
     * @brief 处理一条已对齐到反馈采样时刻的角度误差。
     * @param sample 同坐标系、同时刻的参考减实测角差，单位 rad。
     * @param distance_m 同时刻预测装甲板到云台的空间距离，单位 m。
     * @param armor_index 车辆上选中装甲板的下标。
     * @param received 收到反馈时的单调时钟读数，仅用于判定断流。
     * @return 本次判定及滑动窗口统计，无效、重复或乱序样本返回空。
     * @note 调用方须在规划不连续时重置，并串行调用本类方法。
     */
    std::optional<rm_interfaces::msg::AccuracyDebug> observe(
        const rm_interfaces::msg::TrackingDebug& sample,
        double distance_m,
        int32_t armor_index,
        Time received
    );

    /**
     * @brief 按接收间隔和反馈采样年龄清除过期窗口。
     * @param now 当前单调时钟读数。
     * @param ros_now_ns 当前 ROS 时间，单位 ns。
     * @return 本次清除了超时窗口时返回 true。
     */
    bool expire(Time now, int64_t ros_now_ns);

    /**
     * @brief 将当前装甲板的窗口合格率线性映射到协议速度范围。
     * @param armor_start_ns 当前规划连续选中这块板的起始 ROS 时间，单位 ns。
     * @return 整数发/s，窗口未满或反馈尚未跟上切板时返回 1。
     * @note 每次发指令前先调用 expire，规划中断时须重置统计。
     */
    uint8_t feed_rate_hz(int64_t armor_start_ns) const;

    /**
     * @brief 检查是否已有匹配样本。
     * @return 窗口内存在有效样本时返回 true。
     */
    bool has_sample() const {
        return !samples_.empty();
    }

private:
    /**
     * @brief 判断本段反馈是否已连续覆盖一个统计窗口。
     * @return 已满一窗且窗内至少有两条样本时返回 true。
     */
    bool window_ready() const;

    struct Sample {
        int64_t stamp_ns;
        bool passed;
    };
    AccuracyConfig config_;
    std::deque<Sample> samples_;
    std::string target_id_;
    std::string frame_id_;
    int32_t armor_index_ = -1;
    int64_t start_ns_ = 0;
    uint32_t pass_count_ = 0;
    Time last_received_ {};
};

} // namespace qd::auto_aim
#endif

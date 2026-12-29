#ifndef ARMOR_SOLVER_ACCURACY_MANAGER_HPP_
#define ARMOR_SOLVER_ACCURACY_MANAGER_HPP_

#include <chrono>
#include <cstdint>
#include <deque>
#include <limits>
#include <string>

#include "armor_solver/tracking_monitor.hpp"

namespace qd::auto_aim {

struct AccuracyConfig {
    double horizontal_tolerance_mm = 40.0;
    double vertical_tolerance_mm = 20.0;
    double statistics_window_ms = 100.0;
    double feedback_timeout_ms = 50.0;
};

/** @brief 轮腿单帧开火联锁与独立期望角统计，内部角度均为 rad。 */
struct AccuracySample {
    double distance_m = 0.0;
    // 保留原联锁口径，使用含前移的 MPC 中点参考与反馈的角差。
    double yaw_err = 0.0;
    double pitch_err = 0.0;
    double yaw_limit = 0.0;
    double pitch_limit = 0.0;
    bool yaw_ok = false;
    bool pitch_ok = false;
    // 独立期望角与反馈的时间加权统计，异板或跨板时缺失。
    double yaw_mean = std::numeric_limits<double>::quiet_NaN();
    double pitch_mean = std::numeric_limits<double>::quiet_NaN();
    double rms = std::numeric_limits<double>::quiet_NaN();
    double bias = std::numeric_limits<double>::quiet_NaN();
    double jitter = std::numeric_limits<double>::quiet_NaN();
    double span_ms = std::numeric_limits<double>::quiet_NaN();
};

/** @brief 按板位统计双轴误差，同时提供最新反馈的联锁判定。 */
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
     * @param sample 新对齐的跟踪样本，含两轴总误差（rad）、板位及距离（m）。
     * @return 本条样本可用于联锁时返回 true，无效、重复或乱序时返回 false。
     * @note 调用方须在规划不连续时重置，并串行调用本类方法。
     */
    bool observe(const TrackingMonitor::Result& sample);

    /**
     * @brief 获取与当前连续选板区间匹配的最近一次判定。
     * @param armor_start_ns 最近一次切板或重新建立规划的 ROS 时间，ns。
     * @return 内部只读数据，尚未收到本段反馈时为空。
     * @note 使用前先检查 expire，返回值仅在下一次更新前有效。
     */
    const AccuracySample* current(int64_t armor_start_ns) const;

    /**
     * @brief 按接收间隔和反馈采样年龄清除过期窗口。
     * @param now 当前单调时钟读数。
     * @param ros_now_ns 当前 ROS 时间，单位 ns。
     * @return 本次清除了超时窗口时返回 true。
     */
    bool expire(Time now, int64_t ros_now_ns);

    /**
     * @brief 检查是否已有匹配样本。
     * @return 已有当前板联锁样本时返回 true。
     */
    bool has_sample() const {
        return last_stamp_ns_ > 0;
    }

private:
    struct Sample {
        int64_t stamp_ns;
        double yaw;
        double pitch;
    };

    /**
     * @brief 按右端点样本积分，裁剪窗口时使用负的时间增量。
     * @param sample 对齐后的角度误差，单位 rad。
     * @param dt_ns 本次纳入或移出的时长，单位 ns。
     */
    void accumulate(const Sample& sample, int64_t dt_ns);

    AccuracyConfig config_;
    AccuracySample latest_;
    std::deque<Sample> samples_;
    std::string target_id_;
    std::string frame_id_;
    int32_t armor_index_ = -1;
    int64_t last_stamp_ns_ = 0; // 联锁反馈时间，独立于 RMS 是否有同板数据
    double yaw_sum_ = 0.0;
    double pitch_sum_ = 0.0;
    double squared_sum_ = 0.0;
    Time last_received_ {};
};

} // namespace qd::auto_aim
#endif

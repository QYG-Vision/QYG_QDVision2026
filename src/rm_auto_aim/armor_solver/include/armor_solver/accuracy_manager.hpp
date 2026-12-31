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
    double rms_limit_deg = 0.0; // 手动设置的双轴 RMS 放行上限，0 表示仅统计
    double statistics_window_ms = 40.0;
    double feedback_timeout_ms = 100.0;
    double rms_full_deg = 0.0; // 全速区上界
    double rms_min_deg = 0.0; // 最低速区下界
    int64_t min_feed_rate_hz = 1;
    int64_t max_feed_rate_hz = 20;
};

/** @brief 当前板独立期望角与实测角的瞬时误差和时间加权统计，角度均为 rad。 */
struct AccuracySample {
    double distance_m = 0.0;
    double yaw_err = 0.0;
    double pitch_err = 0.0;
    double yaw_mean = std::numeric_limits<double>::quiet_NaN();
    double pitch_mean = std::numeric_limits<double>::quiet_NaN();
    double rms = std::numeric_limits<double>::quiet_NaN();
    double bias = std::numeric_limits<double>::quiet_NaN();
    double jitter = std::numeric_limits<double>::quiet_NaN();
    double span_ms = std::numeric_limits<double>::quiet_NaN();
    bool window_full = false; // 仅用于调速，首个样本即可参与 RMS 放行判断

    /**
     * @brief 检查双轴 RMS 是否在允许范围内。
     * @param rms_limit_deg 手动设置的放行上限，度，0 表示仅统计。
     * @return 上限有效且统计值未超限时为 true。
     */
    bool within_limit(double rms_limit_deg) const;
};

struct FeedRate {
    double target_hz = std::numeric_limits<double>::quiet_NaN();
    uint8_t requested_hz = 0;
};

/** @brief 按连续选板区间统计双轴误差，供开火判断与跟踪诊断使用。 */
class AccuracyManager {
public:
    using Time = std::chrono::steady_clock::time_point;

    /**
     * @brief 校验误差与速度范围，仅修改阈值或速度时保留窗口。
     * @param config 角度单位为度，时长单位为 ms，拨弹速度为整数发/s。
     * @return 配置合法时返回 true，非法配置不生效。
     */
    bool configure(const AccuracyConfig& config);

    /**
     * @brief 按当前配置将已放行的双轴 RMS 映射为拨弹速度。
     * @param sample 当前板的有效统计，角度单位为 rad。
     * @return 浮点目标和整数请求，窗口未建立时只请求最低速度。
     */
    FeedRate feed_rate(const AccuracySample& sample) const;

    /** @brief 丢弃历史样本，保留当前配置。 */
    void reset();

    /**
     * @brief 处理一条已对齐到反馈采样时刻的角度误差。
     * @param sample 新对齐的跟踪样本，含两轴总误差（rad）、板位及距离（m）。
     * @return 本条样本计入窗口时返回 true，无效、重复或乱序时返回 false。
     * @note 调用方须在规划不连续时重置，并串行调用本类方法。
     */
    bool observe(const TrackingMonitor::Result& sample);

    /**
     * @brief 获取与当前连续选板区间匹配的最新统计。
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
     * @return 窗口内存在有效样本时返回 true。
     */
    bool has_sample() const {
        return !samples_.empty();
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
    double yaw_sum_ = 0.0;
    double pitch_sum_ = 0.0;
    double squared_sum_ = 0.0;
    Time last_received_ {};
};

} // namespace qd::auto_aim
#endif

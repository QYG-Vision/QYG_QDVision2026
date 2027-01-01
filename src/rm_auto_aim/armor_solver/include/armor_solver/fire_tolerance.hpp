#pragma once

#include <cmath>
#include <cstdint>
#include <functional>
#include <limits>
#include <optional>
#include <string_view>

#include "armor_solver/heat_manager.hpp"

namespace qd::auto_aim {

/** @brief 评价角两侧的对称容差，单位 rad。零值表示没有有效解。 */
struct FireTolerance {
    double yaw = 0.0;
    double pitch = 0.0;

    /** @return 两轴均为有限正角时为 true。 */
    bool valid() const {
        return std::isfinite(yaw) && yaw > 0.0 && std::isfinite(pitch) && pitch > 0.0;
    }
};

/** @brief 两轴散布角标准差，单位为度。 */
struct FireToleranceConfig {
    double norm_dispersion_yaw_degree = 0.5;
    double norm_dispersion_pitch_degree = 0.5;
};

/** @brief 对称投影面积映射。角度为面对角绝对值，频率为协议整数发/s。 */
struct FeedRateConfig {
    double full_facing_deg = 20.0;
    double low_facing_deg = 45.0;
    int64_t min_feed_rate_hz = 0;
    int64_t max_feed_rate_hz = 20;

    /**
     * @brief 按同板未来姿态计算许可期间的拨弹请求，不区分旋转方向。
     * @param future_facing_rad 预测到达时刻的板面与视线夹角，rad。
     * @return 四舍五入后的请求，0 是有效速度。配置或预测无效时返回空值。
     */
    std::optional<uint8_t> request_hz(double future_facing_rad) const;
};

/** @brief 评价板在预测到达时刻的位置、方向和未经手动修正的中心仰角，单位 m 和 rad。 */
struct ImpactPlate {
    double x, y, z;
    double yaw;
    double center_pitch;
};

/** @brief 当前哨兵目标有效板面尺寸，单位 m，独立于灯条 PnP 尺寸。 */
struct PlateSize {
    double width;
    double height;
};

/**
 * @brief 按目标类别及本项目的平衡步兵双板模型选择板面尺寸。
 * @param id 跟踪器目标编号。
 * @param count 整车板数。
 * @return 宽度和高度，未知目标返回零尺寸。
 */
PlateSize plate_size(std::string_view id, int count);

/**
 * @brief 从同一块板的左右边缘和上下弹道反解双轴容差。
 * @param plate 与 exp 评价角对应的板，使用水平距离计算散布。
 * @param size 装甲板有效宽高，m。
 * @param config 水平及竖直散布标准差，度。
 * @param pitch_at 与中心使用同一弹道模型，输入绝对高度 m，返回未加手动补偿的仰角 rad。
 * @return 任一轴剩余半尺寸非正、输入无效或边缘无弹道解时返回无效容差。
 */
FireTolerance calculate_fire_tolerance(
    const ImpactPlate& plate,
    PlateSize size,
    const FireToleranceConfig& config,
    const std::function<std::optional<double>(double)>& pitch_at
);

/** @brief 当前决策用的最新同目标、同板、同时间段对齐样本。 */
struct FireSample {
    FireTolerance tolerance;
    double yaw_error;   // rad
    double pitch_error; // rad
    double age_ms;      // ROS 采样年龄
    double received_ms; // 本机收到反馈后经过的单调时间
};

/** @brief 瞬时判定结果，reason 为首个阻止原因或空指针。 */
struct FireDecision {
    const char* reason = nullptr;
    double ratio = std::numeric_limits<double>::quiet_NaN();
    bool tolerance_fire = false;
    uint8_t feed_hz = 0;
};

/**
 * @brief 仅比较本次双轴误差，叠加数据时效和热量约束。零速允许单独观察建议。
 * @param blocked 目标、参考或板段未就绪的原因，均有效时传空指针。
 * @param sample 最新对齐反馈，无样本时为空。
 * @param max_age_ms 采样和接收年龄的共同上限，ms。
 * @param heat 本轮热量状态。
 * @param future_facing_rad 当前指令所选板在未来到达时的面对角，rad。
 * @param feed 频率上下限和投影面积的角度区间。
 * @return 决策快照，任一条件失败均请求零速。
 */
FireDecision evaluate_fire(
    const char* blocked,
    const std::optional<FireSample>& sample,
    double max_age_ms,
    HeatStatus heat,
    double future_facing_rad,
    const FeedRateConfig& feed
);
} // namespace qd::auto_aim

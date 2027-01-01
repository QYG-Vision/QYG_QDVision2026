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

/** @brief 与吉大 fire_ctrl_conf 同名同单位的四个角度参数。 */
struct FireToleranceConfig {
    double norm_dispersion_yaw_degree = 0.5;
    double norm_dispersion_pitch_degree = 0.5;
    double min_fire_thres_yaw_degree = 0.1;
    double min_fire_thres_pitch_degree = 0.1;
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
 * @param config 散布标准差和最小容差，度。
 * @param pitch_at 与中心使用同一弹道模型，输入绝对高度 m，返回未加手动补偿的仰角 rad。
 * @return 原版余量不足时两轴同时取下限。无效输入或无有效弹道时返回无效容差。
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
 * @param min_hz 许可期间的固定请求，后续用作映射下限。
 * @param max_hz 协议请求上限，当前只校验区间。
 * @return 决策快照，任一条件失败均请求零速。
 */
FireDecision evaluate_fire(
    const char* blocked,
    const std::optional<FireSample>& sample,
    double max_age_ms,
    HeatStatus heat,
    int64_t min_hz,
    int64_t max_hz
);
} // namespace qd::auto_aim

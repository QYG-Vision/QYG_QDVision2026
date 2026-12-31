#pragma once

#include <chrono>
#include <cstdint>
#include <limits>
#include <optional>

namespace qd::auto_aim {
struct HeatConfig {
    double feedback_timeout_ms = 300.0;
    double reserve_heat = 20.0; // 除下一发之外保留的热量
};

struct HeatFeedback {
    uint16_t heat = 0;
    uint16_t limit = 0;
    uint16_t age_ms = UINT16_MAX; // 电控组包时的裁判数据年龄，65535 表示未知
    bool valid = false;
    bool online = true; // 只有电控明确上报离线才跳过热量检查
};

enum class HeatStatus : uint8_t {
    UNINITIALIZED = 0,
    NORMAL = 1,
    LIMIT = 2,
    OVERHEAT = 3,
    STALE = 4,
    INVALID = 5,
    OFFLINE = 6
};

/**
 * @brief 判断当前热量状态是否允许开火。
 * @param status 同一决策时刻的热量状态。
 * @return 余量充足或电控仍明确上报离线时为 true。
 */
constexpr bool heat_allows_fire(HeatStatus status) {
    return status == HeatStatus::NORMAL || status == HeatStatus::OFFLINE;
}

struct HeatState {
    static constexpr double UNKNOWN = std::numeric_limits<double>::quiet_NaN();
    HeatStatus status = HeatStatus::UNINITIALIZED;
    double heat = UNKNOWN;
    double limit = UNKNOWN;
    double age_ms = UNKNOWN;
    double boundary = UNKNOWN; // 允许下一发的当前热量上界，负值表示即使零热量也不足
};

/** @brief 按最新裁判反馈判断下一发是否仍能保留指定热量。 */
class HeatManager {
public:
    using Time = std::chrono::steady_clock::time_point;

    /**
     * @brief 保存电控反馈，接收时间回退时撤销旧反馈的许可。
     * @param sample 电控转发的热量、上限、数据年龄和裁判链路状态。
     * @param received 本机收到该帧的单调时刻。
     */
    void observe(HeatFeedback sample, Time received);

    /**
     * @brief 检查串口和裁判数据的时效，再判断热量余量。
     * @param now 与接收时刻使用同一单调时钟的查询时刻。
     * @param config 反馈超时毫秒数和下一发之外的预留热量。
     * @return 当前热量状态、有效反馈值和放行边界，缺失的数值为 NaN。
     */
    HeatState snapshot(Time now, const HeatConfig& config) const;

private:
    std::optional<HeatFeedback> last_;
    Time received_ {};
    bool out_of_order_ = false;
};
} // namespace qd::auto_aim

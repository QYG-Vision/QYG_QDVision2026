#pragma once

#include <chrono>
#include <cstdint>
#include <deque>
#include <limits>
#include <optional>
#include <utility>

namespace qd::auto_aim {
struct HeatConfig {
    double feedback_timeout_ms = 300.0;
    double warning_ratio = 0.85;
    double model_error_threshold = 10.0;
    double statistics_window_s = 1.0;
};

struct HeatFeedback {
    uint16_t heat;
    uint16_t limit;
    uint16_t cooling;
    uint16_t age_ms;
    bool valid;
    bool online;
};

enum class HeatStatus : uint8_t {
    UNINITIALIZED,
    NORMAL,
    WARNING,
    OVERHEAT,
    STALE,
    INVALID,
    OFFLINE
};

struct HeatState {
    static constexpr double UNKNOWN = std::numeric_limits<double>::quiet_NaN();
    HeatStatus status = HeatStatus::UNINITIALIZED;
    const char* reason = "no_feedback";
    bool valid = false;
    bool online = false;
    double heat = UNKNOWN;
    double limit = UNKNOWN;
    double cooling = UNKNOWN;
    double ratio = UNKNOWN;
    double remaining = UNKNOWN;
    double age_ms = UNKNOWN;
    double interval_ms = UNKNOWN;
    double estimated = UNKNOWN;
    double error = UNKNOWN;
    bool model_warning = false;
    bool command_present = false;
    bool violation = false;
    double input = UNKNOWN;
    double output = UNKNOWN;
    double difference = UNKNOWN;
    double second_difference = UNKNOWN;
    double total_variation = 0.0;
};

/** @brief 仅观察裁判反馈与指令，不修改控制消息。所有时间均用同一单调时钟。 */
class HeatManager {
public:
    using Time = std::chrono::steady_clock::time_point;

    /** @brief 保存串口反馈，识别年龄回落或热量变化对应的新样本。 */
    void observe(HeatFeedback sample, Time received);

    /**
     * @brief 记录许可和速度，禁止时有效指令为零。
     * @param input 上游速度上限，发/秒。
     * @param output 下游速度指令，发/秒。
     */
    void record(bool allowed, unsigned input, bool advised, unsigned output, Time now);

    /** @brief 清除指令统计，不影响裁判反馈。 */
    void reset_commands();

    /**
     * @brief 用最新配置检查反馈和统计窗口。
     * @return 当前诊断快照，不能用作裁判解锁判据。
     */
    HeatState snapshot(Time now, const HeatConfig& config);

    /** @brief 根据离散事件离线复算热量，调用方按事件顺序分别传入增量和冷却次数。
     * @return 非负的规则热量。
     */
    static double advance(double heat, unsigned shots, unsigned ticks, double cooling);

private:
    HeatState state_;
    std::optional<HeatFeedback> last_;
    Time received_ {};
    Time sample_time_ {};
    std::deque<std::pair<Time, double>> changes_;
};
} // namespace qd::auto_aim

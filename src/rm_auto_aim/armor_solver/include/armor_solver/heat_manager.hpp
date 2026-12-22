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
    double rate_limit_window_ms = 300.0;
    double warning_enter_ratio = 0.85;
    double warning_exit_ratio = 0.80;
    double model_error_threshold = 10.0;
    double statistics_window_s = 1.0;
    double reserve_heat = 10.0;
    bool control_feed_rate = false;
};

struct HeatCommand {
    bool fire_advice = false;
    uint8_t feed_rate_hz = 0;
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
    uint8_t speed_limit_hz = 0;
    double age_ms = UNKNOWN;
    double interval_ms = UNKNOWN;
    double estimated = UNKNOWN;
    double error = UNKNOWN;
    bool model_warning = false;
    bool command_present = false;
    bool violation = false;
    uint8_t requested_speed_hz = 0;
    double input = UNKNOWN;
    double output = UNKNOWN;
    double difference = UNKNOWN;
    double second_difference = UNKNOWN;
    double total_variation = 0.0;
};

/** @brief 根据裁判反馈限制上游请求并记录有效速度，时间均用同一单调时钟。 */
class HeatManager {
public:
    using Time = std::chrono::steady_clock::time_point;

    /**
     * @brief 保存串口反馈，识别年龄回落或热量变化对应的新样本。
     * @param sample 电控转发的裁判反馈，含组包时样本年龄和链路状态。
     * @param received 本机接收时刻，使用单调时钟。
     * @param config 用于逐帧判断时效和预警回差的参数。
     */
    void observe(HeatFeedback sample, Time received, const HeatConfig& config);

    /**
     * @brief 按当前反馈限制拨弹速度和开火许可，记录限制前后的有效指令。
     * @param allowed 有效参考下的上游开火建议。
     * @param requested 误差系统请求的整数发/s，范围 0～20，允许有效参考请求零速。
     * @param now 本次解算的单调时刻。
     * @param config 当前热量参数，关闭控制时仅记录。
     * @param decision 非空时写入本条指令限速前的热量快照，仅用于调试。
     * @return 最终开火建议及协议速度，热量模块只可降速或撤销许可。
     */
    HeatCommand apply(
        bool allowed,
        uint8_t requested,
        Time now,
        const HeatConfig& config,
        HeatState* decision = nullptr
    );

    /**
     * @brief 记录许可和速度，禁止时有效指令为零。
     * @param allowed 上游开火许可。
     * @param input 上游速度上限，发/秒。
     * @param advised 最终开火建议。
     * @param output 下游速度指令，发/秒。
     * @param now 指令生成的单调时刻。
     */
    void record(bool allowed, unsigned input, bool advised, unsigned output, Time now);

    /** @brief 清除指令统计，不影响裁判反馈。 */
    void reset_commands();

    /**
     * @brief 用最新配置检查反馈和统计窗口。
     * @param now 检查反馈是否过期的单调时刻。
     * @param config 当前热量控制和监测参数。
     * @return 当前反馈状态、热量限速和最近一次指令统计。
     */
    HeatState snapshot(Time now, const HeatConfig& config);

    /** @brief 根据离散事件离线复算热量，调用方按事件顺序分别传入增量和冷却次数。
     * @return 非负的规则热量。
     */
    static double advance(double heat, unsigned shots, unsigned ticks, double cooling);

private:
    /**
     * @brief 按有效热量占比更新预警，回差区内保持原状态。
     * @param ratio 当前热量与上限的比值。
     * @param config 当前预警阈值。
     */
    void update_warning(double ratio, const HeatConfig& config);

    bool warning_ = false;
    HeatState state_;
    std::optional<HeatFeedback> last_;
    Time received_ {};
    Time sample_time_ {};
    std::deque<std::pair<Time, double>> changes_;
};
} // namespace qd::auto_aim

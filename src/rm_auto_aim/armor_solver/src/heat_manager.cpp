#include "armor_solver/heat_manager.hpp"

#include <algorithm>
#include <cmath>

namespace qd::auto_aim {
namespace {
    using Milliseconds = std::chrono::duration<double, std::milli>;
    constexpr double HEAT_PER_SHOT = 10.0;
    constexpr uint8_t MAX_RATE_HZ = 20;

    /** @brief 检查能否还原样本时间。@return 反馈是否可参与跨帧比较。 */
    bool usable(const HeatFeedback& f) {
        return f.online && f.valid && f.limit > 0 && f.age_ms != UINT16_MAX;
    }

    /**
     * @brief 按整发余量和预警区冷却速率计算热量上限允许的拨弹速度。
     * @param s 已校验在线且新鲜的裁判反馈快照。
     * @param config 包含额外预留热量和余量限速窗口的配置。
     * @return 最大整数发/s，0 表示应撤销开火建议。
     */
    uint8_t rate_limit(const HeatState& s, const HeatConfig& config) {
        if (s.remaining <= 0.0 || !std::isfinite(config.reserve_heat) || config.reserve_heat < 0.0
            || !std::isfinite(config.rate_limit_window_ms) || config.rate_limit_window_ms <= 0.0
            || !std::isfinite(config.feedback_timeout_ms) || config.feedback_timeout_ms <= 0.0
            || !std::isfinite(config.warning_enter_ratio)
            || !std::isfinite(config.warning_exit_ratio))
        {
            return 0;
        }
        // 不提前计入未来冷却。按独立的限速窗口分配余量。
        const double shots = std::floor((s.remaining - config.reserve_heat) / HEAT_PER_SHOT);
        if (shots < 1.0) {
            return 0;
        }
        double cap = std::floor(shots * 1000.0 / config.rate_limit_window_ms);
        if (s.status == HeatStatus::WARNING) {
            cap = std::min(cap, std::floor(s.cooling / HEAT_PER_SHOT));
        }
        return static_cast<uint8_t>(std::min<double>(MAX_RATE_HZ, cap));
    }
} // namespace

double HeatManager::advance(double heat, unsigned shots, unsigned ticks, double cooling) {
    return std::max(0.0, heat + HEAT_PER_SHOT * shots - ticks * cooling / 10.0);
}

void HeatManager::update_warning(double ratio, const HeatConfig& config) {
    if (ratio >= config.warning_enter_ratio) {
        warning_ = true;
    } else if (ratio <= config.warning_exit_ratio) {
        warning_ = false;
    }
}

void HeatManager::observe(HeatFeedback f, Time received, const HeatConfig& config) {
    // 两次指令之间也可能短暂越过预警阈值。
    if (usable(f) && f.age_ms < config.feedback_timeout_ms) {
        update_warning(static_cast<double>(f.heat) / f.limit, config);
    }
    const auto stamp = received - std::chrono::milliseconds(f.age_ms);
    const bool restart = !last_ || !usable(*last_) || !usable(f) || last_->limit != f.limit
        || last_->cooling != f.cooling;
    if (restart) {
        state_.interval_ms = state_.estimated = state_.error = HeatState::UNKNOWN;
        sample_time_ = stamp;
    } else if (f.age_ms < last_->age_ms || f.heat != last_->heat || stamp - sample_time_ >= std::chrono::milliseconds(50))
    {
        // 转发频率与裁判相近时年龄可恰好相同，按还原时间跨过半个周期识别新帧。
        const double dt = Milliseconds(stamp - sample_time_).count();
        state_.interval_ms = state_.estimated = state_.error = HeatState::UNKNOWN;
        if (dt > 0) {
            state_.interval_ms = dt;
            // 未提供逐发事件或冷却相位，只估计无新增热量时的基线。
            const auto ticks = static_cast<unsigned>(std::round(dt / 100.0));
            state_.estimated = advance(last_->heat, 0, ticks, f.cooling);
            state_.error = f.heat - state_.estimated;
        }
        sample_time_ = stamp;
    }
    received_ = received;
    last_ = f;
}

HeatCommand HeatManager::apply(
    bool allowed,
    uint8_t requested,
    Time now,
    const HeatConfig& config,
    HeatState* decision
) {
    uint8_t cap = MAX_RATE_HZ;
    if (config.control_feed_rate || decision != nullptr) {
        const auto state = snapshot(now, config);
        if (config.control_feed_rate) {
            cap = state.speed_limit_hz;
        }
        if (decision != nullptr) {
            *decision = state;
        }
    }
    HeatCommand result;
    if (requested > 0) {
        // 有效参考在串口上最小为 1 发/s，禁止时必须同时撤销开火建议。
        result.fire_advice = allowed && cap > 0;
        result.feed_rate_hz = cap > 0 ? std::min(requested, cap) : 1;
    }
    record(allowed, requested, result.fire_advice, result.feed_rate_hz, now);
    return result;
}

void HeatManager::reset_commands() {
    changes_.clear();
    state_.command_present = state_.violation = false;
    state_.requested_speed_hz = 0;
    state_.input = state_.output = HeatState::UNKNOWN;
    state_.difference = state_.second_difference = HeatState::UNKNOWN;
    state_.total_variation = 0;
}

void HeatManager::record(bool allowed, unsigned input, bool advised, unsigned output, Time now) {
    const double effective = advised ? output : 0;
    if (state_.command_present) {
        const double delta = effective - state_.output;
        state_.second_difference = delta - state_.difference;
        state_.difference = delta;
        if (delta != 0) {
            changes_.emplace_back(now, std::abs(delta));
            state_.total_variation += std::abs(delta);
        }
    }
    state_.command_present = true;
    state_.requested_speed_hz = static_cast<uint8_t>(std::min<unsigned>(input, MAX_RATE_HZ));
    state_.input = allowed ? input : 0;
    state_.output = effective;
    state_.violation =
        advised && (!allowed || output > input || output == 0 || output > MAX_RATE_HZ);
}

HeatState HeatManager::snapshot(Time now, const HeatConfig& config) {
    const auto window = std::chrono::duration<double>(config.statistics_window_s);
    while (!changes_.empty() && now - changes_.front().first >= window) {
        state_.total_variation -= changes_.front().second;
        changes_.pop_front();
    }
    HeatState s = state_;
    if (!last_) {
        return s;
    }
    const auto& f = *last_;
    s.online = f.online;
    const double elapsed_ms = Milliseconds(now - received_).count();
    if (f.age_ms != UINT16_MAX) {
        s.age_ms = f.age_ms + elapsed_ms;
    }
    // 裁判离线也需要电控持续确认，不能用断流前的离线标志一直放行。
    if (elapsed_ms >= config.feedback_timeout_ms) {
        s.status = HeatStatus::STALE;
        s.reason = "serial_timeout";
        s.estimated = s.error = HeatState::UNKNOWN;
        return s;
    }
    if (!usable(f) || s.age_ms >= config.feedback_timeout_ms) {
        s.status = HeatStatus::INVALID;
        s.reason = "invalid_feedback";
        if (!f.online) {
            s.status = HeatStatus::OFFLINE;
            s.reason = "offline";
            // 电控明确上报裁判离线时只看上游误差调速，不沿用上次在线的限速。
            s.speed_limit_hz = MAX_RATE_HZ;
        } else if (s.age_ms >= config.feedback_timeout_ms) {
            // 电控超时会同时清除有效位，年龄已知时优先报告超时。
            s.status = HeatStatus::STALE;
            s.reason = "timeout";
        } else if (f.valid && f.limit == 0) {
            s.reason = "zero_limit";
        } else if (f.valid && f.age_ms == UINT16_MAX) {
            s.reason = "unknown_age";
        }
        s.estimated = s.error = HeatState::UNKNOWN;
        return s;
    }
    s.valid = true;
    s.heat = f.heat;
    s.limit = f.limit;
    s.cooling = f.cooling;
    s.ratio = s.heat / s.limit;
    s.remaining = s.limit - s.heat;
    // 在线修改阈值时立即重新判断最新有效样本。
    update_warning(s.ratio, config);
    if (s.interval_ms >= config.feedback_timeout_ms) {
        s.estimated = s.error = HeatState::UNKNOWN;
    }
    s.model_warning = std::abs(s.error) >= config.model_error_threshold;
    if (s.heat > s.limit) {
        s.status = HeatStatus::OVERHEAT;
        s.reason = "over_limit";
    } else if (warning_) {
        s.status = HeatStatus::WARNING;
        s.reason = s.remaining == 0.0 ? "at_limit" : "warning_ratio";
    } else {
        s.status = HeatStatus::NORMAL;
        s.reason = "normal";
    }
    s.speed_limit_hz = rate_limit(s, config);
    return s;
}
} // namespace qd::auto_aim

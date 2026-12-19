#include "armor_solver/heat_manager.hpp"

#include <algorithm>
#include <cmath>

namespace qd::auto_aim {
namespace {
    using Milliseconds = std::chrono::duration<double, std::milli>;

    /** @brief 检查能否还原样本时间。@return 反馈是否可参与跨帧比较。 */
    bool usable(const HeatFeedback& f) {
        return f.online && f.valid && f.limit > 0 && f.age_ms != UINT16_MAX;
    }
} // namespace

double HeatManager::advance(double heat, unsigned shots, unsigned ticks, double cooling) {
    return std::max(0.0, heat + 10.0 * shots - ticks * cooling / 10.0);
}

void HeatManager::observe(HeatFeedback f, Time received) {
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

void HeatManager::reset_commands() {
    changes_.clear();
    state_.command_present = state_.violation = false;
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
    state_.input = allowed ? input : 0;
    state_.output = effective;
    state_.violation = advised && (!allowed || output > input || output == 0 || output > 20);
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
    if (f.age_ms != UINT16_MAX) {
        s.age_ms = f.age_ms + Milliseconds(now - received_).count();
    }
    if (!usable(f) || s.age_ms >= config.feedback_timeout_ms) {
        s.status = HeatStatus::INVALID;
        s.reason = "invalid_feedback";
        if (!f.online) {
            s.status = HeatStatus::OFFLINE;
            s.reason = "offline";
        } else if (f.valid && f.limit == 0) {
            s.reason = "zero_limit";
        } else if (f.valid && f.age_ms == UINT16_MAX) {
            s.reason = "unknown_age";
        } else if (usable(f)) {
            s.status = HeatStatus::STALE;
            s.reason = "timeout";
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
    if (s.interval_ms >= config.feedback_timeout_ms) {
        s.estimated = s.error = HeatState::UNKNOWN;
    }
    s.model_warning = std::abs(s.error) >= config.model_error_threshold;
    if (s.heat > s.limit) {
        s.status = HeatStatus::OVERHEAT;
        s.reason = "over_limit";
    } else if (s.ratio >= config.warning_ratio) {
        s.status = HeatStatus::WARNING;
        s.reason = "warning_ratio";
    } else {
        s.status = HeatStatus::NORMAL;
        s.reason = "normal";
    }
    return s;
}
} // namespace qd::auto_aim

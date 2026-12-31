#include "armor_solver/heat_manager.hpp"

#include <cmath>

namespace qd::auto_aim {
namespace {
    using Milliseconds = std::chrono::duration<double, std::milli>;
    constexpr double HEAT_PER_SHOT = 10.0;
} // namespace

void HeatManager::observe(HeatFeedback sample, Time received) {
    out_of_order_ = last_ && received < received_;
    if (!out_of_order_) {
        last_ = sample;
        received_ = received;
    }
}

HeatState HeatManager::snapshot(Time now, const HeatConfig& config) const {
    HeatState state;
    if (!last_) {
        return state;
    }
    if (now < received_ || !std::isfinite(config.feedback_timeout_ms)
        || config.feedback_timeout_ms <= 0.0)
    {
        state.status = HeatStatus::INVALID;
        return state;
    }

    const auto& sample = *last_;
    const double elapsed_ms = Milliseconds(now - received_).count();
    if (!out_of_order_ && sample.age_ms != UINT16_MAX) {
        state.age_ms = sample.age_ms + elapsed_ms;
    }
    // 断流优先，旧的离线标志不能持续放行。
    if (elapsed_ms >= config.feedback_timeout_ms) {
        state.status = HeatStatus::STALE;
    } else if (out_of_order_ || !std::isfinite(config.reserve_heat) || config.reserve_heat < 0.0) {
        state.status = HeatStatus::INVALID;
    } else if (!sample.online) {
        state.status = HeatStatus::OFFLINE;
    } else if (state.age_ms >= config.feedback_timeout_ms) {
        // 电控可能在数据超时的同时清除有效位。
        state.status = HeatStatus::STALE;
    } else if (!sample.valid || sample.limit == 0 || sample.age_ms == UINT16_MAX) {
        state.status = HeatStatus::INVALID;
    } else {
        state.heat = sample.heat;
        state.limit = sample.limit;
        state.boundary = state.limit - config.reserve_heat - HEAT_PER_SHOT;
        if (state.heat > state.limit) {
            state.status = HeatStatus::OVERHEAT;
        } else if (state.heat > state.boundary) {
            state.status = HeatStatus::LIMIT;
        } else {
            state.status = HeatStatus::NORMAL;
        }
    }
    return state;
}
} // namespace qd::auto_aim

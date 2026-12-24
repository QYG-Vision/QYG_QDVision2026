#include "armor_solver/vision_delay_monitor.hpp"

#include <algorithm>
#include <limits>

#include "rm_utils/vision_state_machine.hpp"

namespace qd::auto_aim {

std::optional<rm_interfaces::msg::VisionDelay> VisionDelayMonitor::record(
    const utils::ArmorFrame& frame,
    const FrameProcessing& processing
) {
    constexpr std::int64_t WINDOW_NS = 1'000'000'000;
    constexpr double MISSING = std::numeric_limits<double>::quiet_NaN();
    const auto& timing = frame.timing;
    if (timing.input_ns <= 0 || timing.queued_ns < timing.input_ns
        || processing.popped_ns < timing.queued_ns || processing.finished_ns < processing.popped_ns
        || (!samples_.empty() && processing.finished_ns <= samples_.back().finished_ns))
    {
        return std::nullopt;
    }

    // 分别核对生产端与消费端预算，避免跨线程相加掩盖无效打点。
    auto before_queue = timing.queued_ns - timing.input_ns;
    auto after_queue = processing.finished_ns - processing.popped_ns;
    for (const auto ns: { timing.detect_ns, timing.pnp_ns }) {
        if (ns < 0 || ns > before_queue) {
            return std::nullopt;
        }
        before_queue -= ns;
    }
    for (const auto ns: { processing.lock_wait_ns, processing.tf_ns, processing.yaw_pnp_ns,
                          processing.tracker_ns }) {
        if (ns < 0 || ns > after_queue) {
            return std::nullopt;
        }
        after_queue -= ns;
    }

    rm_interfaces::msg::VisionDelay msg;
    msg.header = frame.header;
    msg.frame = frame.sequence;
    msg.complete = processing.complete;
    msg.tracking = processing.complete && processing.tracking;
    const auto& stamp = frame.header.stamp;
    const auto image_ns = static_cast<std::int64_t>(stamp.sec) * 1'000'000'000 + stamp.nanosec;
    msg.input = stamp.nanosec < 1'000'000'000U && image_ns > 0 && timing.input_ros_ns >= image_ns
        ? (timing.input_ros_ns - image_ns) * 1e-6
        : MISSING;
    msg.detect = timing.detect_ns * 1e-6;
    msg.pnp = timing.pnp_ns * 1e-6;
    msg.queue = (processing.popped_ns - timing.queued_ns) * 1e-6;
    msg.lock_wait = processing.lock_wait_ns * 1e-6;
    msg.tf = processing.tf_ns * 1e-6;
    msg.yaw_pnp = msg.complete ? processing.yaw_pnp_ns * 1e-6 : MISSING;
    msg.tracker = msg.complete ? processing.tracker_ns * 1e-6 : MISSING;
    msg.other = (before_queue + after_queue) * 1e-6;
    msg.vision = MISSING;
    msg.vision_avg = MISSING;
    msg.vision_p95 = MISSING;

    const auto cutoff = processing.finished_ns - WINDOW_NS;
    while (!samples_.empty() && samples_.front().finished_ns <= cutoff) {
        samples_.pop_front();
    }
    if (msg.complete) {
        msg.vision = (processing.finished_ns - timing.input_ns) * 1e-6;
        samples_.push_back({ processing.finished_ns, msg.vision });
    }
    msg.count = static_cast<std::uint32_t>(samples_.size());
    if (!samples_.empty()) {
        scratch_.clear();
        double sum = 0.0;
        for (const auto& sample: samples_) {
            scratch_.push_back(sample.vision_ms);
            sum += sample.vision_ms;
        }
        msg.vision_avg = sum / samples_.size();
        const auto rank = scratch_.begin() + (95 * samples_.size() - 1) / 100;
        std::nth_element(scratch_.begin(), rank, scratch_.end());
        msg.vision_p95 = *rank;
    }
    return msg;
}

} // namespace qd::auto_aim

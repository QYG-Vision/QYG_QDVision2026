#pragma once

#include <cstdint>
#include <deque>
#include <optional>
#include <vector>

#include "rm_interfaces/msg/vision_delay.hpp"

namespace qd::utils {
struct ArmorFrame;
}

namespace qd::auto_aim {

/** @brief 单帧从共享槽取出到目标缓存更新的打点，全部使用本机单调时钟，单位 ns。 */
struct FrameProcessing {
    std::int64_t popped_ns = 0;
    std::int64_t lock_wait_ns = 0;
    std::int64_t tf_ns = 0;
    std::int64_t yaw_pnp_ns = 0;
    std::int64_t tracker_ns = 0;
    std::int64_t finished_ns = 0; // 写入缓存或 TF 失败时刻
    bool complete = false;
    bool tracking = false;
};

/** @brief 每个取出的共享帧统计一次，不依赖解算定时器频率或串口状态。 */
class VisionDelayMonitor {
public:
    /**
     * @brief 分解单帧耗时，按完成时刻统计最近一秒成功写入目标缓存的帧。
     * @param frame 同帧的原图头、序号和检测打点，不读取图像及装甲板内容。
     * @param processing 取帧及处理耗时，TF 失败时仅显示已执行的阶段。
     * @return 毫秒诊断值，单调时钟顺序异常或分段重叠时无结果。
     * @note 仅由共享帧消费线程调用。无效图像时间戳不影响本机耗时统计。
     */
    std::optional<rm_interfaces::msg::VisionDelay> record(
        const utils::ArmorFrame& frame,
        const FrameProcessing& processing
    );

    /** @brief 停止订阅时清空统计窗口。 */
    void reset() { samples_.clear(); }

private:
    struct Sample {
        std::int64_t finished_ns;
        double vision_ms;
    };
    std::deque<Sample> samples_;
    std::vector<double> scratch_;
};

} // namespace qd::auto_aim

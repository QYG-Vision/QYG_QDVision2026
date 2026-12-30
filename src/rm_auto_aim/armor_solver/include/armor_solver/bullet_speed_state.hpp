#ifndef ARMOR_SOLVER_BULLET_SPEED_STATE_HPP_
#define ARMOR_SOLVER_BULLET_SPEED_STATE_HPP_

#include <cmath>
#include "rm_utils/common.hpp"

namespace qd::auto_aim {

/** @brief 收到首个有效弹速反馈后启用固定弹速。 */
class BulletSpeedState {
public:
    /** @brief 检查弹速是否为有限正数。 */
    static bool is_valid_sample(double raw_speed) {
        return std::isfinite(raw_speed) && raw_speed > 0.0;
    }

    /**
     * @brief 处理一条新的弹速样本。
     * @param raw_speed 弹速样本，单位米每秒；非正值或非有限值会被忽略。
     */
    void update(double raw_speed) {
        if (!is_valid_sample(raw_speed)) {
            return;
        }
        has_valid_feedback_ = true;
    }

    /** @brief 返回解算弹速（m/s），首次有效反馈前返回 0。 */
    double value() const { return has_valid_feedback_ ? kFixedBulletSpeedMps : 0.0; }

private:
    bool has_valid_feedback_ = false;
};

} // namespace qd::auto_aim

#endif // ARMOR_SOLVER_BULLET_SPEED_STATE_HPP_

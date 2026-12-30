#include "armor_solver/bullet_speed_state.hpp"

#include <gtest/gtest.h>
#include <limits>

namespace qd::auto_aim {

TEST(BulletSpeedStateTest, UsesFixedSpeedRegardlessOfReportedValue) {
    BulletSpeedState speed;
    EXPECT_DOUBLE_EQ(speed.value(), 0.0);

    speed.update(9.7);
    EXPECT_DOUBLE_EQ(speed.value(), 23.0);
    speed.update(25.0);
    EXPECT_DOUBLE_EQ(speed.value(), 23.0);
}

TEST(BulletSpeedStateTest, InvalidMeasurementsCannotEnableOrChangeSpeed) {
    BulletSpeedState speed;
    speed.update(0.0);
    speed.update(-1.0);
    speed.update(std::numeric_limits<double>::infinity());
    speed.update(std::numeric_limits<double>::quiet_NaN());
    EXPECT_DOUBLE_EQ(speed.value(), 0.0);
    speed.update(9.7);

    speed.update(0.0);
    speed.update(std::numeric_limits<double>::quiet_NaN());
    EXPECT_DOUBLE_EQ(speed.value(), 23.0);
}

} // namespace qd::auto_aim

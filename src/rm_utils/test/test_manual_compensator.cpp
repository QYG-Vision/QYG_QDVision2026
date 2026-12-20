#include "rm_utils/math/manual_compensator.hpp"

#include <cmath>
#include <gtest/gtest.h>
#include <string>
#include <vector>

namespace qd {
namespace {

    TEST(ManualCompensatorTest, selects_distance_row_at_shared_boundary_in_either_order) {
        const std::string near_row = "0.01 3.0 -3.0 3.0 1.5 0.0";
        const std::string far_row = "3.0 6.0 -3.0 3.0 2.3 0.6";
        const std::vector<double> no_offset { 0.0, 0.0 };
        for (const bool reverse: { false, true }) {
            SCOPED_TRACE(reverse);
            ManualCompensator table;
            const std::vector<std::string> rows { reverse ? far_row : near_row,
                                                  reverse ? near_row : far_row };
            ASSERT_TRUE(table.updateMapFlow(rows));

            EXPECT_EQ(table.angleHardCorrect(0.0, 0.0), no_offset);
            const auto near = table.angleHardCorrect(0.01, -3.0);
            ASSERT_EQ(near.size(), 2U);
            EXPECT_DOUBLE_EQ(near[0], 1.5 * M_PI / 180.0);
            EXPECT_DOUBLE_EQ(near[1], 0.0);
            EXPECT_EQ(table.angleHardCorrect(std::nextafter(3.0, 0.0), 0.0), near);

            const auto far = table.angleHardCorrect(3.0, 0.0);
            ASSERT_EQ(far.size(), 2U);
            EXPECT_DOUBLE_EQ(far[0], 2.3 * M_PI / 180.0);
            EXPECT_DOUBLE_EQ(far[1], 0.6 * M_PI / 180.0);
            EXPECT_EQ(table.angleHardCorrect(6.0, 0.0), no_offset);
            EXPECT_EQ(table.angleHardCorrect(3.0, 3.0), no_offset);
        }
    }

    TEST(ManualCompensatorTest, selects_height_row_at_shared_boundary) {
        ManualCompensator table;
        ASSERT_TRUE(table.updateMap({ 1.0, 4.0 }, { 0.0, 2.0 }, 0.1, 0.2));
        ASSERT_TRUE(table.updateMap({ 1.0, 4.0 }, { -2.0, 0.0 }, 0.3, 0.4));

        EXPECT_EQ(table.angleHardCorrect(1.0, -2.0), (std::vector<double> { 0.3, 0.4 }));
        EXPECT_EQ(table.angleHardCorrect(1.0, 0.0), (std::vector<double> { 0.1, 0.2 }));
        EXPECT_EQ(table.angleHardCorrect(1.0, 2.0), (std::vector<double> { 0.0, 0.0 }));
    }

    TEST(ManualCompensatorTest, rejects_overlapping_and_duplicate_regions) {
        ManualCompensator table;
        ASSERT_TRUE(table.updateMap({ 1.0, 4.0 }, { -1.0, 1.0 }, 0.1, 0.2));
        EXPECT_FALSE(table.updateMap({ 1.0, 4.0 }, { -1.0, 1.0 }, 0.3, 0.4));
        EXPECT_FALSE(table.updateMap({ 0.0, 5.0 }, { -2.0, 2.0 }, 0.3, 0.4));
        EXPECT_FALSE(table.updateMap({ 3.0, 5.0 }, { 0.0, 2.0 }, 0.3, 0.4));
    }

} // namespace
} // namespace qd

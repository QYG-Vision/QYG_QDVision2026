#include <array>
#include <chrono>
#include <cstdint>
#include <cstring>
#include <limits>

#include "gtest/gtest.h"
#include "rm_interfaces/msg/gimbal_cmd.hpp"
#include "rm_interfaces/msg/serial_receive_data.hpp"
#include "rm_serial_driver/feedback_pose_timing.hpp"
#include "rm_serial_driver/protocol/sentry_protocol.hpp"
#include "rm_utils/time_synchronizer.hpp"

namespace {
using ProtocolSentry = qd::serial_driver::protocol::ProtocolSentry;
using qd::serial_driver::decode_pose_data_age;

template <typename Packet>
std::array<uint8_t, sizeof(Packet)> raw_bytes(const Packet &packet) {
    std::array<uint8_t, sizeof(Packet)> bytes{};
    std::memcpy(bytes.data(), &packet, bytes.size());
    return bytes;
}

float read_float32_be(const ProtocolSentry::Float32Be &field) {
    uint32_t bits = 0;
    for (const uint8_t byte : field.bytes) {
        bits = (bits << 8) | byte;
    }
    float value = 0.0f;
    std::memcpy(&value, &bits, sizeof(value));
    return value;
}

/**
 * @brief 构造各轴同一时刻、以弧度及其导数表示的完整规划参考。
 * @return 用于独立字节样例核对的有效规划消息。
 */
rm_interfaces::msg::GimbalCmd reference() {
    rm_interfaces::msg::GimbalCmd command;
    command.reference_valid = true;
    command.fire_advice = true;
    command.feed_rate_hz = 12;
    command.yaw = 0.5;
    command.pitch = -0.25;
    command.distance = 1.25;
    command.id = "3";
    command.target_v_yaw = 0.125;
    command.yaw_vel_rad_s = 1.0f;
    command.pitch_vel_rad_s = -1.0f;
    command.yaw_acc_rad_s2 = 2.0f;
    command.pitch_acc_rad_s2 = -2.0f;
    return command;
}

const std::array<uint8_t, 40> INVALID_COMMAND{
    0xfe, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0xbf, 0x80, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x0d
};
TEST(SentryCommandEncoding, matchesIndependent40ByteGoldenCommand) {
    const std::array<uint8_t, 40> expected{
        0xfe, 0x01, 0x3f, 0x00, 0x00, 0x00, 0xbe, 0x80,
        0x00, 0x00, 0x3f, 0xa0, 0x00, 0x00, 0x03, 0x3e,
        0x00, 0x00, 0x00, 0x01, 0x0c, 0x00, 0x3f, 0x80,
        0x00, 0x00, 0xbf, 0x80, 0x00, 0x00, 0x40, 0x00,
        0x00, 0x00, 0xc0, 0x00, 0x00, 0x00, 0x00, 0x0d
    };
    EXPECT_EQ(sizeof(ProtocolSentry::SendPacket), 40U);
    auto command = reference();
    // 同机 ROS 计时元数据不得影响线路上的 40 字节。
    command.image_stamp.sec = 1;
    command.solve_start_stamp.sec = 2;
    command.solve_start_steady_ns = 3'000'000'000;
    command.solver_time_ns = 123'456;
    EXPECT_EQ(raw_bytes(ProtocolSentry::encode(command, 3)), expected);
}

TEST(SentryCommandEncoding, rejectsMissingPlanningAndNonpositiveOrUnderflowingDistance) {
    auto command = reference();
    command.reference_valid = false;
    EXPECT_EQ(raw_bytes(ProtocolSentry::encode(command, 3)), INVALID_COMMAND);
    for (const double distance : {0.0, -1.0, 1e-300}) {
        command = reference();
        command.distance = distance;
        EXPECT_EQ(raw_bytes(ProtocolSentry::encode(command, 3)), INVALID_COMMAND);
    }
}

TEST(SentryCommandEncoding, preservesDirectFloatValuesAndSmallPositiveDistance) {
    auto command = reference();
    command.yaw = 1000.125;
    command.pitch = -1000.125;
    command.target_v_yaw = 10000.125;
    command.distance = 0.001;
    command.yaw_acc_rad_s2 = 1000.0f;
    const auto packet = ProtocolSentry::encode(command, 3);
    EXPECT_FLOAT_EQ(read_float32_be(packet.yaw), 1000.125f);
    EXPECT_FLOAT_EQ(read_float32_be(packet.pitch), -1000.125f);
    EXPECT_FLOAT_EQ(read_float32_be(packet.distance), 0.001f);
    EXPECT_FLOAT_EQ(read_float32_be(packet.target_v_yaw), 10000.125f);
    EXPECT_FLOAT_EQ(read_float32_be(packet.yaw_acc_rad_s2), 1000.0f);
    EXPECT_EQ(packet.target_state, 1);
}

TEST(SentryCommandEncoding, rejectsNonfiniteAndOverflowInEveryPhysicalField) {
    for (const double invalid : {std::numeric_limits<double>::quiet_NaN(),
                                 std::numeric_limits<double>::infinity(),
                                 -std::numeric_limits<double>::infinity(), 1e300, -1e300}) {
        auto command = reference();
        command.yaw = invalid;
        EXPECT_EQ(raw_bytes(ProtocolSentry::encode(command, 1)), INVALID_COMMAND);
        command = reference();
        command.pitch = invalid;
        EXPECT_EQ(raw_bytes(ProtocolSentry::encode(command, 1)), INVALID_COMMAND);
        command = reference();
        command.distance = invalid;
        EXPECT_EQ(raw_bytes(ProtocolSentry::encode(command, 1)), INVALID_COMMAND);
        command = reference();
        command.target_v_yaw = invalid;
        EXPECT_EQ(raw_bytes(ProtocolSentry::encode(command, 1)), INVALID_COMMAND);
    }
    auto command = reference();
    command.yaw_vel_rad_s = std::numeric_limits<float>::infinity();
    EXPECT_EQ(raw_bytes(ProtocolSentry::encode(command, 1)), INVALID_COMMAND);
    command = reference();
    command.pitch_vel_rad_s = std::numeric_limits<float>::quiet_NaN();
    EXPECT_EQ(raw_bytes(ProtocolSentry::encode(command, 1)), INVALID_COMMAND);
    command = reference();
    command.yaw_acc_rad_s2 = -std::numeric_limits<float>::infinity();
    EXPECT_EQ(raw_bytes(ProtocolSentry::encode(command, 1)), INVALID_COMMAND);
    command = reference();
    command.pitch_acc_rad_s2 = std::numeric_limits<float>::infinity();
    EXPECT_EQ(raw_bytes(ProtocolSentry::encode(command, 1)), INVALID_COMMAND);
    EXPECT_EQ(raw_bytes(ProtocolSentry::encode(reference(), 10)), INVALID_COMMAND);
}

TEST(SentryProtocolEncoding, decodes45ByteFeedbackAndRefereeData) {
    const std::array<uint8_t, 45> bytes{
        0xfe, 0x01, 0xbe, 0x00, 0x00, 0x00, 0x3e, 0x80,
        0x00, 0x00, 0x3f, 0x80, 0x00, 0x00, 0x3f, 0x00,
        0x00, 0x00, 0x41, 0x80, 0x00, 0x00, 0x12, 0x34,
        0x56, 0x78, 0x3f, 0x00, 0x00, 0x00, 0xbf, 0x00,
        0x00, 0x00, 0x93, 0x01, 0x23, 0x04, 0x56, 0x00,
        0x78, 0x07, 0x00, 0x4b, 0x0d
    };
    ProtocolSentry::ReceivePacket frame;
    std::memcpy(&frame, bytes.data(), bytes.size());
    rm_interfaces::msg::SerialReceiveData data;
    ASSERT_TRUE(ProtocolSentry::decode(frame, data));
    EXPECT_EQ(data.mode, 1);
    EXPECT_FLOAT_EQ(data.roll, -0.125f);
    EXPECT_FLOAT_EQ(data.pitch, 0.25f);
    EXPECT_FLOAT_EQ(data.yaw_large, 1.0f);
    EXPECT_FLOAT_EQ(data.yaw_small, 0.5f);
    EXPECT_FLOAT_EQ(data.yaw, data.yaw_small);
    EXPECT_FLOAT_EQ(data.bullet_speed, 16.0f);
    EXPECT_EQ(data.mcu_timestamp, 0x12345678U);
    EXPECT_FLOAT_EQ(data.yaw_actual_vel_rad_s, 0.5f);
    EXPECT_FLOAT_EQ(data.pitch_actual_vel_rad_s, -0.5f);
    EXPECT_TRUE(data.dual_yaw_feedback);
    EXPECT_TRUE(data.pose_valid);
    EXPECT_TRUE(data.pose_age_supported);
    EXPECT_EQ(data.pose_age_ms, 19U);
    EXPECT_EQ(data.judge_system_data.barrel_heat, 0x0123U);
    EXPECT_EQ(data.judge_system_data.heat_limit, 0x0456U);
    EXPECT_EQ(data.judge_system_data.cooling_value, 0x0078U);
    EXPECT_TRUE(data.judge_system_data.heat_valid);
    EXPECT_TRUE(data.judge_system_data.bullet_speed_valid);
    EXPECT_TRUE(data.judge_system_data.referee_online);
    EXPECT_EQ(data.judge_system_data.heat_age_ms, 75U);

    const auto original = data;
    auto invalid = frame;
    invalid.yaw_large.bytes = {0x7f, 0xc0, 0x00, 0x00};
    EXPECT_FALSE(ProtocolSentry::decode(invalid, data));
    EXPECT_EQ(data, original);

    invalid = frame;
    invalid.referee_flags = 0x80;
    EXPECT_FALSE(ProtocolSentry::decode(invalid, data));
    EXPECT_EQ(data, original);
}

TEST(SentryCommandEncoding, permitsZeroAndClampsRateWhenAuthorized) {
    EXPECT_EQ(rm_interfaces::msg::GimbalCmd{}.feed_rate_hz, 0U);
    auto command = reference();
    command.feed_rate_hz = 0;
    const auto zero = ProtocolSentry::encode(command, 3);
    EXPECT_EQ(zero.target_state, 1U);
    EXPECT_EQ(zero.feed_rate_hz, 0U);
    EXPECT_EQ(zero.fire_advice, 1U);

    command.feed_rate_hz = 255;
    const auto packet = ProtocolSentry::encode(command, 3);
    EXPECT_EQ(packet.feed_rate_hz, 20U);
    EXPECT_EQ(packet.fire_advice, 1U);
}

TEST(SentryCommandEncoding, revocationClearsRateAndPreservesTrackingReference) {
    auto command = reference();
    auto expected = ProtocolSentry::encode(command, 3);
    expected.fire_advice = 0;
    expected.feed_rate_hz = 0;
    command.fire_advice = false;
    for (const auto rate : {0, 12, 20, 255}) {
        command.feed_rate_hz = rate;
        EXPECT_EQ(raw_bytes(ProtocolSentry::encode(command, 3)), raw_bytes(expected));
    }
}

TEST(SentryProtocolEncoding, rejectsReservedRefereeFlags) {
    ProtocolSentry::ReceivePacket frame;
    rm_interfaces::msg::SerialReceiveData data;
    for (uint8_t flag : {0x08, 0x10, 0x20, 0x40, 0x80}) {
        frame.referee_flags = flag;
        EXPECT_FALSE(ProtocolSentry::decode(frame, data));
    }
}

TEST(SentryProtocolEncoding, preservesHeatAgeIndependentlyOfHeatValidity) {
    ProtocolSentry::ReceivePacket frame;
    rm_interfaces::msg::SerialReceiveData data;
    const auto& judge = data.judge_system_data;
    EXPECT_EQ(judge.heat_age_ms, 0xffffU);
    frame.referee_flags = 0x01;
    frame.heat_age_ms.bytes = {0, 0};
    ASSERT_TRUE(ProtocolSentry::decode(frame, data));
    EXPECT_EQ(judge.heat_age_ms, 0U);
    EXPECT_TRUE(judge.heat_valid);

    frame.referee_flags = 0;
    frame.heat_age_ms.bytes = {0xff, 0xfe};
    ASSERT_TRUE(ProtocolSentry::decode(frame, data));
    EXPECT_EQ(judge.heat_age_ms, 65534U);
    EXPECT_FALSE(judge.heat_valid);

    frame.heat_age_ms.bytes = {0xff, 0xff};
    ASSERT_TRUE(ProtocolSentry::decode(frame, data));
    EXPECT_EQ(judge.heat_age_ms, 0xffffU);
}

TEST(SentryProtocolEncoding, clearsInvalidHeatData) {
    ProtocolSentry::ReceivePacket frame;
    frame.mode = 1;
    frame.barrel_heat.bytes = {0x01, 0x23};
    frame.heat_limit.bytes = {0x04, 0x56};
    frame.cooling_value.bytes = {0x00, 0x78};
    frame.referee_flags = 0x02;

    rm_interfaces::msg::SerialReceiveData data;
    ASSERT_TRUE(ProtocolSentry::decode(frame, data));
    EXPECT_EQ(data.judge_system_data.barrel_heat, 0U);
    EXPECT_EQ(data.judge_system_data.heat_limit, 0U);
    EXPECT_EQ(data.judge_system_data.cooling_value, 0U);
    EXPECT_FALSE(data.judge_system_data.heat_valid);
    EXPECT_TRUE(data.judge_system_data.bullet_speed_valid);
    EXPECT_FALSE(data.judge_system_data.referee_online);
}

TEST(SentryPoseTiming, propagatesInvalidAndLegacyPoseInReusedMessage) {
    ProtocolSentry::ReceivePacket frame{};
    rm_interfaces::msg::SerialReceiveData data;
    frame.pose_age_byte = 0xff;
    ASSERT_TRUE(ProtocolSentry::decode(frame, data));
    EXPECT_FALSE(data.pose_valid);
    EXPECT_TRUE(data.pose_age_supported);
    EXPECT_EQ(data.pose_age_ms, 127U);

    frame.pose_age_byte = 0x00;
    ASSERT_TRUE(ProtocolSentry::decode(frame, data));
    EXPECT_TRUE(data.pose_valid);
    EXPECT_FALSE(data.pose_age_supported);
    EXPECT_EQ(data.pose_age_ms, 0U);
}

TEST(SentryPoseTiming, supportsLegacyTaggedAndInvalidAge) {
    const auto legacy = decode_pose_data_age(0x00);
    EXPECT_FALSE(legacy.supported);
    EXPECT_TRUE(legacy.valid);
    EXPECT_EQ(legacy.milliseconds, 0U);

    const auto fresh = decode_pose_data_age(0x80);
    EXPECT_TRUE(fresh.supported);
    EXPECT_TRUE(fresh.valid);
    EXPECT_EQ(fresh.milliseconds, 0U);

    const auto delayed = decode_pose_data_age(0x93);
    EXPECT_TRUE(delayed.supported);
    EXPECT_TRUE(delayed.valid);
    EXPECT_EQ(delayed.milliseconds, 19U);

    const auto maximum = decode_pose_data_age(0xfe);
    EXPECT_TRUE(maximum.valid);
    EXPECT_EQ(maximum.milliseconds, 126U);

    const auto invalid = decode_pose_data_age(0xff);
    EXPECT_TRUE(invalid.supported);
    EXPECT_FALSE(invalid.valid);
    EXPECT_EQ(invalid.milliseconds, 127U);
}

TEST(SentryTimeSynchronizer, mapsRawMicrosecondsAcrossWrapWithDelayedReception) {
    ProtocolSentry::ReceivePacket frame {};
    rm_interfaces::msg::SerialReceiveData data;
    qd::utils::TimeSynchronizer sync;
    frame.mcu_timestamp.bytes = { 0xff, 0xff, 0xff, 0x06 }; // 距离回绕还有 250 µs
    ASSERT_TRUE(ProtocolSentry::decode(frame, data));
    const int64_t first = sync.sync_us_to_ns(data.mcu_timestamp, 1'000'000'000'000);
    // 故意延迟收包。若用毫秒换算，PLL 会贴到收包时间，掩盖原始计数的错误。
    frame.mcu_timestamp.bytes = { 0, 0, 0, 0 };
    ASSERT_TRUE(ProtocolSentry::decode(frame, data));
    const int64_t wrapped = sync.sync_us_to_ns(data.mcu_timestamp, first + 10'000'000);
    EXPECT_EQ(wrapped - first, 250'000);
    EXPECT_EQ(sync.sync_us_to_ns(0, first + 11'000'000), wrapped);
    EXPECT_EQ(sync.sync_us_to_ns(0xffffffffU, first + 12'000'000), wrapped);
    frame.mcu_timestamp.bytes = { 0, 0, 0x13, 0x88 };
    ASSERT_TRUE(ProtocolSentry::decode(frame, data));
    const int64_t next = sync.sync_us_to_ns(data.mcu_timestamp, first + 13'000'000);
    EXPECT_NEAR(next - wrapped, 5'000'000, 1);
}

TEST(SentryTimeSynchronizer, preservesSingleMicrosecondAtRosEpoch) {
    qd::utils::TimeSynchronizer sync;
    constexpr int64_t START_NS = 1'800'000'000'123'456'789;
    EXPECT_EQ(sync.sync_us_to_ns(0xffffffffU, START_NS), START_NS);
    EXPECT_EQ(sync.sync_us_to_ns(0, START_NS + 12'000), START_NS + 1000);
    EXPECT_EQ(sync.sync_us_to_ns(1, START_NS + 15'000), START_NS + 2000);
    sync.reset();
    EXPECT_EQ(sync.sync_us_to_ns(0, START_NS + 123'456), START_NS + 123'456);
}

TEST(SentryTimeSynchronizer, distinguishesQueuedFramesFromClockJumps) {
    qd::utils::TimeSynchronizer sync;
    double mapped = sync.sync(0, 1000.0, true);
    // 后续反馈稳定排队 20 ms，累计超过 2 秒也不应触发重新锚定。
    for (uint32_t i = 1; i <= 600; ++i) {
        mapped = sync.sync(i * 5000U, 1000.020 + i * 0.005, true);
    }
    EXPECT_NEAR(mapped, 1003.0, 0.0002);
}

TEST(SentryTimeSynchronizer, reanchorsOnRestartAndLargeForwardJumpInMicroseconds) {
    qd::utils::TimeSynchronizer sync;
    const double first = sync.sync(10'000'000U, 1000.0, true);
    EXPECT_DOUBLE_EQ(sync.sync(0, 1000.001, true), first);
    EXPECT_DOUBLE_EQ(sync.sync(1000, 1000.002, true), first);
    EXPECT_DOUBLE_EQ(sync.sync(2000, 1000.003, true), 1000.003);
    EXPECT_NEAR(sync.sync(2500, 1000.005, true), 1000.0035, 1e-9);
    EXPECT_DOUBLE_EQ(sync.sync(5'002'500, 1000.006, true), 1000.006);
    EXPECT_NEAR(sync.sync(5'002'625, 1000.008, true), 1000.006125, 1e-9);
}

TEST(SentryPoseTiming, warnsOnceForMillisecondFirmwareAcrossWrap) {
    using namespace std::chrono_literals;
    const std::chrono::steady_clock::time_point start {};
    qd::serial_driver::TimestampUnitCheck old_firmware;
    qd::serial_driver::TimestampUnitCheck new_firmware;
    for (uint32_t i = 0; i <= 40; ++i) {
        const auto received = start + i * 5ms;
        EXPECT_EQ(old_firmware.looks_like_ms(0xffffffceU + i * 5U, received), i == 20);
        EXPECT_FALSE(new_firmware.looks_like_ms(0xffff0000U + i * 5000U, received));
    }
}

TEST(SentryPoseTiming, ignoresRepeatedTicksAndRestartsTheUnitCheckAfterReboot) {
    using namespace std::chrono_literals;
    const std::chrono::steady_clock::time_point start {};
    qd::serial_driver::TimestampUnitCheck check;
    for (uint32_t i = 0; i <= 20; ++i) {
        EXPECT_FALSE(check.looks_like_ms(5000, start + i * 5ms));
    }
    EXPECT_FALSE(check.looks_like_ms(5100, start + 105ms));
    for (uint32_t i = 0; i <= 20; ++i) {
        EXPECT_EQ(check.looks_like_ms(i * 5U, start + 110ms + i * 5ms), i == 20);
    }
}

TEST(PoseSync, RestoresQueuedFramesAcrossWrapAndSkipsRepeatedOrOldTicks) {
    using Sync = qd::utils::TimeSynchronizer;
    using Status = Sync::Status;
    const int64_t wall = 1'800'000'000'123'456'789;
    Sync sync;
    Sync::Batch batch { wall, 1'000'000'000, true };
    for (uint32_t tick: { 0U - 5000U, 0U, 0U, 0U - 2500U })
        batch.include(tick);
    const auto first = sync.observe(0U - 5000U, batch);
    const auto second = sync.observe(0, batch);
    EXPECT_TRUE(first.accepted());
    EXPECT_TRUE(second.accepted());
    EXPECT_EQ(second.stamp_ns, wall);
    EXPECT_EQ(second.stamp_ns - first.stamp_ns, 5'000'000);
    EXPECT_EQ(sync.observe(0, batch).status, Status::DUPLICATE);
    for (int n = 0; n < 5; ++n) {
        const auto old = sync.observe(0U - 2500U, batch);
        EXPECT_EQ(old.status, Status::OUT_OF_ORDER);
        EXPECT_FALSE(old.accepted());
    }
}

TEST(PoseSync, FrozenTickCannotReanchorUntilTheCounterAdvances) {
    using Sync = qd::utils::TimeSynchronizer;
    using Status = Sync::Status;
    Sync sync;
    const auto sample = [&](uint32_t tick, int64_t ms) {
        Sync::Batch batch { 1'000'000'000 + ms * 1'000'000, ms * 1'000'000, true };
        batch.include(tick);
        return sync.observe(tick, batch);
    };
    EXPECT_EQ(sample(42000, 0).status, Status::NORMAL);
    EXPECT_EQ(sample(42000, 5).status, Status::DUPLICATE);
    EXPECT_EQ(sample(42000, 210).status, Status::STALE);
    EXPECT_EQ(sample(42000, 211).status, Status::STALE);
    EXPECT_FALSE(sample(41000, 215).accepted());
    EXPECT_EQ(sample(43000, 220).status, Status::RESET);
    EXPECT_EQ(sample(44000, 221).status, Status::NORMAL);
}

TEST(PoseSync, DistinguishesRebootFromRepeatedLatePackets) {
    using Sync = qd::utils::TimeSynchronizer;
    using Status = Sync::Status;
    Sync sync;
    const auto sample = [&](uint32_t tick, int64_t ms) {
        Sync::Batch batch { ms * 1'000'000, ms * 1'000'000, true };
        batch.include(tick);
        return sync.observe(tick, batch);
    };
    EXPECT_TRUE(sample(100000, 0).accepted());
    EXPECT_EQ(sample(1000, 1).status, Status::OUT_OF_ORDER);
    EXPECT_EQ(sample(900, 2).status, Status::OUT_OF_ORDER);
    EXPECT_EQ(sample(800, 3).status, Status::OUT_OF_ORDER);
    EXPECT_EQ(sample(1800, 4).status, Status::OUT_OF_ORDER);
    EXPECT_EQ(sample(2800, 5).status, Status::RESET);
    EXPECT_EQ(sample(3800, 6).status, Status::NORMAL);
}

TEST(LegacyMillisecondSynchronizer, retainsDuplicateTimeAndUnwrapsThroughZero) {
    qd::utils::TimeSynchronizer sync;
    const auto first = sync.sync(0xfffffffeU, 1000.0);
    EXPECT_DOUBLE_EQ(sync.sync(0xfffffffeU, 1001.0), first);
    const auto wrapped = sync.sync(0, 1000.002);
    EXPECT_NEAR(wrapped, 1000.002, 1e-6);
    EXPECT_DOUBLE_EQ(sync.sync(0, 1002.0), wrapped);
    EXPECT_DOUBLE_EQ(sync.sync(0xffffffffU, 1003.0), wrapped);
    EXPECT_NEAR(sync.sync(1, 1000.003), 1000.003, 1e-6);
    sync.reset();
    EXPECT_DOUBLE_EQ(sync.sync(0, 2000.0), 2000.0);
    EXPECT_DOUBLE_EQ(sync.sync(0, 2001.0), 2000.0);
}

TEST(LegacyMillisecondSynchronizer, recoversAfterMcuTimestampRestart) {
    qd::utils::TimeSynchronizer sync;
    EXPECT_DOUBLE_EQ(sync.sync(1000000U, 1000.0), 1000.0);
    EXPECT_NEAR(sync.sync(1000100U, 1000.1), 1000.1, 1e-6);

    // MCU 重启后时间戳从较大值回到零，连续几个新包后应重新锚定到 PC 时钟。
    EXPECT_DOUBLE_EQ(sync.sync(0U, 1000.2), 1000.1);
    EXPECT_DOUBLE_EQ(sync.sync(1U, 1000.3), 1000.1);
    EXPECT_NEAR(sync.sync(2U, 1000.4), 1000.4, 1e-6);
    EXPECT_NEAR(sync.sync(102U, 1000.5), 1000.5, 1e-6);
}

TEST(LegacyMillisecondSynchronizer, rejectsOneOutOfOrderPacketWithoutReset) {
    qd::utils::TimeSynchronizer sync;
    EXPECT_DOUBLE_EQ(sync.sync(0xfffffffeU, 1000.0), 1000.0);
    EXPECT_NEAR(sync.sync(0U, 1000.002), 1000.002, 1e-6);

    // 回绕后的旧包只应被丢弃，后续正常包仍按回绕后的序列继续同步。
    EXPECT_DOUBLE_EQ(sync.sync(0xffffffffU, 1000.003), 1000.002);
    EXPECT_NEAR(sync.sync(1U, 1000.003), 1000.003, 1e-6);
}

TEST(LegacyMillisecondSynchronizer, recoversFromLargeInRangeTimestampJump) {
    qd::utils::TimeSynchronizer sync;
    EXPECT_DOUBLE_EQ(sync.sync(3000000000U, 1000.0), 1000.0);

    // 重启后的新值仍可能落在半回绕范围内，需按 PC 时间重新锚定。
    EXPECT_NEAR(sync.sync(1000U, 1000.1), 1000.1, 1e-6);
    EXPECT_NEAR(sync.sync(1100U, 1000.2), 1000.2, 1e-6);
}
} // namespace

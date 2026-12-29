#include <array>
#include <chrono>
#include <cstdint>
#include <limits>
#include <string>
#include <vector>

#include "gtest/gtest.h"
#include "rm_serial_driver/feedback_pose_timing.hpp"
#include "rm_serial_driver/protocol.hpp"
#include "rm_utils/time_synchronizer.hpp"

namespace {
namespace v2 = qd::serial_driver::v2;
using qd::serial_driver::decode_pose_data_age;

class TestProtocol : public qd::serial_driver::protocol::Protocol {
public:
    using Protocol::encodeGimbalCommand;
    using Protocol::decodeFeedback;
    void send(const rm_interfaces::msg::GimbalCmd&) override {}
    bool receive(rm_interfaces::msg::SerialReceiveData&) override { return false; }
    std::vector<rclcpp::SubscriptionBase::SharedPtr>
    getSubscriptions(rclcpp::Node::SharedPtr) override { return {}; }
    std::vector<rclcpp::Client<rm_interfaces::srv::SetMode>::SharedPtr>
    getClients(rclcpp::Node::SharedPtr) const override { return {}; }
    std::string getErrorMessage() override { return {}; }
};

/**
 * @brief 构造各轴同一时刻、以弧度及其导数表示的完整规划参考。
 * @return 用于独立字节样例核对的有效规划消息。
 */
rm_interfaces::msg::GimbalCmd reference() {
    rm_interfaces::msg::GimbalCmd command;
    command.reference_valid = true;
    command.fire_advice = true;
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

const v2::CommandFrame INVALID_COMMAND{
    0xfe, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0xbf, 0x80, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x0d
};
const v2::FeedbackFrame FEEDBACK{
    0xfe, 0x01, 0xbe, 0x00, 0x00, 0x00, 0x3e, 0x80,
    0x00, 0x00, 0x3f, 0x80, 0x00, 0x00, 0x41, 0x80,
    0x00, 0x00, 0x12, 0x34, 0x56, 0x78, 0x3f, 0x00,
    0x00, 0x00, 0xbf, 0x00, 0x00, 0x00, 0x00, 0x0d
};

TEST(ProtocolEncoding, matchesIndependent40ByteGoldenCommand) {
    TestProtocol protocol;
    const v2::CommandFrame expected{
        0xfe, 0x01, 0x3f, 0x00, 0x00, 0x00, 0xbe, 0x80,
        0x00, 0x00, 0x3f, 0xa0, 0x00, 0x00, 0x03, 0x3e,
        0x00, 0x00, 0x00, 0x01, 0x00, 0x00, 0x3f, 0x80,
        0x00, 0x00, 0xbf, 0x80, 0x00, 0x00, 0x40, 0x00,
        0x00, 0x00, 0xc0, 0x00, 0x00, 0x00, 0x00, 0x0d
    };
    EXPECT_EQ(sizeof(v2::CommandFrame), 40U);
    EXPECT_EQ(sizeof(v2::FeedbackFrame), 32U);
    EXPECT_EQ(protocol.encodeGimbalCommand(reference()), expected);
}

TEST(ProtocolEncoding, rejectsMissingPlanningAndNonpositiveOrUnderflowingDistance) {
    TestProtocol protocol;
    auto command = reference();
    command.reference_valid = false;
    EXPECT_EQ(protocol.encodeGimbalCommand(command), INVALID_COMMAND);
    for (const double distance : {0.0, -1.0, 1e-300}) {
        command = reference();
        command.distance = distance;
        EXPECT_EQ(protocol.encodeGimbalCommand(command), INVALID_COMMAND);
    }
}

TEST(ProtocolEncoding, preservesDirectFloatValuesAndSmallPositiveDistance) {
    TestProtocol protocol;
    auto command = reference();
    command.yaw = 1000.125;
    command.pitch = -1000.125;
    command.target_v_yaw = 10000.125;
    command.distance = 0.001;
    command.yaw_acc_rad_s2 = 1000.0f;
    const auto packet = protocol.encodeGimbalCommand(command);
    EXPECT_FLOAT_EQ(v2::getFloat(packet.data() + 2), 1000.125f);
    EXPECT_FLOAT_EQ(v2::getFloat(packet.data() + 6), -1000.125f);
    EXPECT_FLOAT_EQ(v2::getFloat(packet.data() + 10), 0.001f);
    EXPECT_FLOAT_EQ(v2::getFloat(packet.data() + 15), 10000.125f);
    EXPECT_FLOAT_EQ(v2::getFloat(packet.data() + 30), 1000.0f);
    EXPECT_EQ(packet[19], 1);
}

TEST(ProtocolEncoding, rejectsNonfiniteAndOverflowInEveryPhysicalField) {
    struct WideCommand {
        bool reference_valid = true;
        bool fire_advice = true;
        double yaw = 0, pitch = 0, distance = 1, target_v_yaw = 0;
        double yaw_vel_rad_s = 0, pitch_vel_rad_s = 0;
        double yaw_acc_rad_s2 = 0, pitch_acc_rad_s2 = 0;
    };
    const std::array<double WideCommand::*, 8> fields{
        &WideCommand::yaw, &WideCommand::pitch, &WideCommand::distance,
        &WideCommand::target_v_yaw, &WideCommand::yaw_vel_rad_s,
        &WideCommand::pitch_vel_rad_s, &WideCommand::yaw_acc_rad_s2,
        &WideCommand::pitch_acc_rad_s2
    };
    for (const double invalid : {std::numeric_limits<double>::quiet_NaN(),
                                 std::numeric_limits<double>::infinity(),
                                 -std::numeric_limits<double>::infinity(), 1e300, -1e300}) {
        for (const auto field : fields) {
            WideCommand command;
            command.*field = invalid;
            EXPECT_EQ(v2::encode(command, 1), INVALID_COMMAND);
        }
    }
    EXPECT_EQ(v2::encode(WideCommand{}, 10), INVALID_COMMAND);
}

TEST(ProtocolEncoding, decodes32ByteGoldenFeedbackAndRejectsWithoutMutation) {
    TestProtocol protocol;
    rm_interfaces::msg::SerialReceiveData data;
    ASSERT_TRUE(protocol.decodeFeedback(FEEDBACK, data));
    EXPECT_EQ(data.mode, 1);
    EXPECT_FLOAT_EQ(data.roll, -0.125f);
    EXPECT_FLOAT_EQ(data.pitch, 0.25f);
    EXPECT_FLOAT_EQ(data.yaw, 1.0f);
    EXPECT_FLOAT_EQ(data.bullet_speed, 16.0f);
    EXPECT_EQ(data.mcu_timestamp, 0x12345678U);
    EXPECT_FLOAT_EQ(data.yaw_actual_vel_rad_s, 0.5f);
    EXPECT_FLOAT_EQ(data.pitch_actual_vel_rad_s, -0.5f);
    const auto original = data;
    for (const auto index : {0, 1, 31}) {
        auto bad = FEEDBACK;
        bad[index] = 0xff;
        EXPECT_FALSE(protocol.decodeFeedback(bad, data));
        EXPECT_EQ(data, original);
    }
    for (const auto offset : {2, 6, 10, 14, 22, 26}) {
        for (const float invalid : {std::numeric_limits<float>::infinity(),
                                    -std::numeric_limits<float>::infinity(),
                                    std::numeric_limits<float>::quiet_NaN()}) {
            auto bad = FEEDBACK;
            v2::putFloat(bad.data() + offset, invalid);
            EXPECT_FALSE(protocol.decodeFeedback(bad, data));
            EXPECT_EQ(data, original);
        }
    }
    ASSERT_TRUE(protocol.decodeFeedback(FEEDBACK, data));
    EXPECT_EQ(data, original);
}

TEST(ProtocolEncoding, validatesAndExposesPoseAgeByte) {
    TestProtocol protocol;
    rm_interfaces::msg::SerialReceiveData data;

    for (const uint8_t timing_byte : {uint8_t{0x00}, uint8_t{0x80}, uint8_t{0x93},
                                      uint8_t{0xfe}, uint8_t{0xff}}) {
        auto frame = FEEDBACK;
        frame[30] = timing_byte;
        ASSERT_TRUE(protocol.decodeFeedback(frame, data));
        EXPECT_EQ(protocol.get_pose_timing_byte(), timing_byte);
    }

    for (const uint8_t reserved : {uint8_t{0x01}, uint8_t{0x40}, uint8_t{0x7f}}) {
        auto frame = FEEDBACK;
        frame[30] = reserved;
        EXPECT_FALSE(protocol.decodeFeedback(frame, data));
        EXPECT_EQ(protocol.get_pose_timing_byte(), 0xff);
    }
}

TEST(PoseDataAge, supportsLegacyTaggedAndInvalidAge) {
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

    EXPECT_FALSE(decode_pose_data_age(0x01).valid);
    EXPECT_FALSE(decode_pose_data_age(0x7f).valid);
}

TEST(ProtocolEncoding, energyModesCannotSendValidReferences) {
    TestProtocol protocol;
    rm_interfaces::msg::SerialReceiveData data;
    for (uint8_t mode = 0; mode <= 5; ++mode) {
        auto frame = FEEDBACK;
        frame[1] = mode;
        ASSERT_TRUE(protocol.decodeFeedback(frame, data));
        const auto command = protocol.encodeGimbalCommand(reference());
        EXPECT_EQ(command[19], mode <= 1 ? 1 : 0);
        if (mode > 1) {
            EXPECT_EQ(command, INVALID_COMMAND);
        }
    }
}

TEST(ProtocolEncoding, acceptsTimestampZeroAndMaximum) {
    TestProtocol protocol;
    rm_interfaces::msg::SerialReceiveData data;
    for (const uint32_t timestamp : {0U, std::numeric_limits<uint32_t>::max()}) {
        auto frame = FEEDBACK;
        v2::put(frame.data() + 18, timestamp, 4);
        ASSERT_TRUE(protocol.decodeFeedback(frame, data));
        EXPECT_EQ(data.mcu_timestamp, timestamp);
    }
}

TEST(V2TimeSynchronizer, preservesRawMicrosecondsAcrossWrapWithDelayedReception) {
    TestProtocol protocol;
    rm_interfaces::msg::SerialReceiveData data;
    qd::utils::TimeSynchronizer sync;
    auto frame = FEEDBACK;
    frame[30] = 0x93; // 采样时间改为微秒，快照年龄仍为 19 ms。
    v2::put(frame.data() + 18, 0xffffff06U, 4);
    ASSERT_TRUE(protocol.decodeFeedback(frame, data));
    EXPECT_EQ(decode_pose_data_age(protocol.get_pose_timing_byte()).milliseconds, 19U);
    const int64_t first = sync.sync_us_to_ns(data.mcu_timestamp, 1'000'000'000'000);
    // 故意延迟收包，避免实际到达时刻掩盖单位错误。
    v2::put(frame.data() + 18, 0, 4);
    ASSERT_TRUE(protocol.decodeFeedback(frame, data));
    const int64_t wrapped = sync.sync_us_to_ns(data.mcu_timestamp, first + 10'000'000);
    EXPECT_EQ(wrapped - first, 250'000);
    EXPECT_EQ(sync.sync_us_to_ns(0, first + 11'000'000), wrapped);
    EXPECT_EQ(sync.sync_us_to_ns(0xffffffffU, first + 12'000'000), wrapped);
    v2::put(frame.data() + 18, 5000, 4);
    ASSERT_TRUE(protocol.decodeFeedback(frame, data));
    const int64_t next = sync.sync_us_to_ns(data.mcu_timestamp, first + 13'000'000);
    EXPECT_NEAR(next - wrapped, 5'000'000, 1);
}

TEST(V2TimeSynchronizer, preservesSingleMicrosecondAtRosEpoch) {
    qd::utils::TimeSynchronizer sync;
    constexpr int64_t START_NS = 1'800'000'000'123'456'789;
    EXPECT_EQ(sync.sync_us_to_ns(0xffffffffU, START_NS), START_NS);
    EXPECT_EQ(sync.sync_us_to_ns(0, START_NS + 12'000), START_NS + 1000);
    EXPECT_EQ(sync.sync_us_to_ns(1, START_NS + 15'000), START_NS + 2000);
    sync.reset();
    EXPECT_EQ(sync.sync_us_to_ns(0, START_NS + 123'456), START_NS + 123'456);
}

TEST(V2TimeSynchronizer, distinguishesQueuedFramesFromClockJumps) {
    qd::utils::TimeSynchronizer sync;
    double mapped = sync.sync(0, 1000.0, true);
    // 后续反馈稳定排队 20 ms，累计超过 2 秒也不应触发重新锚定。
    for (uint32_t i = 1; i <= 600; ++i) {
        mapped = sync.sync(i * 5000U, 1000.020 + i * 0.005, true);
    }
    EXPECT_NEAR(mapped, 1003.0, 0.0002);
}

TEST(V2TimeSynchronizer, reanchorsOnRestartAndLargeForwardJumpInMicroseconds) {
    qd::utils::TimeSynchronizer sync;
    const double first = sync.sync(10'000'000U, 1000.0, true);
    EXPECT_DOUBLE_EQ(sync.sync(0, 1000.001, true), first);
    EXPECT_DOUBLE_EQ(sync.sync(1000, 1000.002, true), first);
    EXPECT_DOUBLE_EQ(sync.sync(2000, 1000.003, true), 1000.003);
    EXPECT_NEAR(sync.sync(2500, 1000.005, true), 1000.0035, 1e-9);
    EXPECT_DOUBLE_EQ(sync.sync(5'002'500, 1000.006, true), 1000.006);
    EXPECT_NEAR(sync.sync(5'002'625, 1000.008, true), 1000.006125, 1e-9);
}

TEST(PoseDataAge, warnsOnceForMillisecondFirmwareAcrossWrap) {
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

TEST(PoseDataAge, ignoresRepeatedTicksAndRestartsTheUnitCheckAfterReboot) {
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

#include <fcntl.h>
#include <poll.h>
#include <stdlib.h>
#include <termios.h>
#include <unistd.h>

#include <algorithm>
#include <array>
#include <cstdint>
#include <memory>
#include <vector>

#include "rm_serial_driver/fixed_packet_tool.hpp"
#include "rm_serial_driver/protocol/sentry_protocol.hpp"
#include "rm_serial_driver/uart_transporter.hpp"
#include "gtest/gtest.h"

namespace {

class UartTransporterTest: public ::testing::Test {
protected:
    /** @brief 创建伪终端串口，使回归测试无需连接真实电控。 */
    void SetUp() override {
        master_fd_ = posix_openpt(O_RDWR | O_NOCTTY);
        ASSERT_GE(master_fd_, 0);
        ASSERT_EQ(grantpt(master_fd_), 0);
        ASSERT_EQ(unlockpt(master_fd_), 0);
        const char* slave_path = ptsname(master_fd_);
        ASSERT_NE(slave_path, nullptr);
        slave_fd_ = ::open(slave_path, O_RDWR | O_NOCTTY);
        ASSERT_GE(slave_fd_, 0);
        transporter_ = std::make_shared<qd::serial_driver::UartTransporter>(slave_path, 921600);
    }

    /** @brief 关闭串口和伪终端，包括断言提前退出后的资源。 */
    void TearDown() override {
        if (transporter_) {
            transporter_->close();
        }
        if (slave_fd_ >= 0) {
            ::close(slave_fd_);
        }
        if (master_fd_ >= 0) {
            ::close(master_fd_);
        }
    }

    int master_fd_ { -1 };
    int slave_fd_ { -1 };
    std::shared_ptr<qd::serial_driver::UartTransporter> transporter_;
};

TEST_F(UartTransporterTest, preserves_binary_frame_with_inherited_parmrk) {
    struct termios options {};
    ASSERT_EQ(tcgetattr(slave_fd_, &options), 0);
    // 复现设备继承 PARMRK 的状态，确保有效 0xff 不会被终端重复。
    options.c_iflag |= PARMRK;
    options.c_iflag &= ~ISTRIP;
    ASSERT_EQ(tcsetattr(slave_fd_, TCSANOW, &options), 0);

    ASSERT_TRUE(transporter_->open()) << transporter_->errorMessage();
    ASSERT_EQ(tcgetattr(slave_fd_, &options), 0);
    EXPECT_EQ(options.c_iflag & PARMRK, 0U);

    const std::array<uint8_t, 16> frame { 0xff, 0x00, 0x00, 0x23, 0x08, 0x0d, 0xff, 0xf4,
                                          0x05, 0xdc, 0x00, 0x02, 0xd2, 0xc5, 0x00, 0x0d };
    ASSERT_EQ(::write(master_fd_, frame.data(), frame.size()), static_cast<ssize_t>(frame.size()));

    struct pollfd readable {
        slave_fd_, POLLIN, 0
    };
    ASSERT_EQ(::poll(&readable, 1, 1000), 1);
    ASSERT_NE(readable.revents & POLLIN, 0);
    std::array<uint8_t, 32> received {};
    ASSERT_EQ(transporter_->read(received.data(), received.size()), static_cast<int>(frame.size()));
    EXPECT_TRUE(std::equal(frame.begin(), frame.end(), received.begin()));
}

TEST_F(UartTransporterTest, receives_first_packet_without_failed_read_to_open_device) {
    ASSERT_FALSE(transporter_->isOpen());
    qd::serial_driver::FixedPacketTool<32> packet_tool(transporter_);
    ASSERT_TRUE(transporter_->isOpen());

    const std::array<uint8_t, 32> frame{
        0xfe, 0x01, 0xbe, 0x00, 0x00, 0x00, 0x3e, 0x80,
        0x00, 0x00, 0x3f, 0x80, 0x00, 0x00, 0x41, 0x80,
        0x00, 0x00, 0x12, 0x34, 0x56, 0x78, 0x3f, 0x00,
        0x00, 0x00, 0xbf, 0x00, 0x00, 0x00, 0x00, 0x0d
    };
    ASSERT_EQ(::write(master_fd_, frame.data(), frame.size()), static_cast<ssize_t>(frame.size()));
    struct pollfd readable {
        slave_fd_, POLLIN, 0
    };
    ASSERT_EQ(::poll(&readable, 1, 1000), 1);
    ASSERT_NE(readable.revents & POLLIN, 0);

    qd::serial_driver::FixedPacket<32> received;
    ASSERT_TRUE(packet_tool.recvPacket(received));
    EXPECT_TRUE(std::equal(frame.begin(), frame.end(), received.buffer()));
}

TEST_F(UartTransporterTest, decodes_one_batch_with_per_frame_age_and_skips_bad_mode) {
    using namespace qd::serial_driver::protocol;
    const char* path = ptsname(master_fd_);
    ASSERT_NE(path, nullptr);
    ProtocolSentry protocol(path, 921600, false);
    constexpr size_t FRAME_SIZE = 45;
    constexpr size_t TICK_LOW = 25;
    constexpr size_t AGE = 34;
    std::array<uint8_t, 3 * FRAME_SIZE> bytes{};
    for (size_t i = 0; i < 3; ++i) {
        const auto offset = i * FRAME_SIZE;
        bytes[offset] = 0xfe;
        bytes[offset + 1] = i == 1 ? 6 : 1;
        bytes[offset + TICK_LOW] = static_cast<uint8_t>(i + 1);
        bytes[offset + AGE] = i == 0 ? 0x85 : 0xff;
        bytes[offset + FRAME_SIZE - 1] = 0x0d;
    }
    ASSERT_EQ(::write(master_fd_, bytes.data(), bytes.size()), static_cast<ssize_t>(bytes.size()));
    struct pollfd readable {slave_fd_, POLLIN, 0};
    ASSERT_EQ(::poll(&readable, 1, 1000), 1);
    std::vector<FeedbackSample> batch(1);
    ASSERT_TRUE(protocol.receive_batch(batch));
    ASSERT_EQ(batch.size(), 2U);
    EXPECT_EQ(batch[0].data.mcu_timestamp, 1U);
    EXPECT_EQ(batch[0].timing_byte, 0x85);
    EXPECT_EQ(batch[1].data.mcu_timestamp, 3U);
    EXPECT_EQ(batch[1].timing_byte, 0xff);
    EXPECT_TRUE(batch[0].data.pose_valid);
    EXPECT_FALSE(batch[1].data.pose_valid);
}

} // namespace

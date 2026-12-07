#include <fcntl.h>
#include <poll.h>
#include <stdlib.h>
#include <termios.h>
#include <unistd.h>

#include <algorithm>
#include <array>
#include <chrono>
#include <cstdint>
#include <memory>

#include "rm_serial_driver/fixed_packet_tool.hpp"
#include "rm_serial_driver/protocol/infantry_protocol.hpp"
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

TEST_F(UartTransporterTest, idle_read_times_out_without_waiting_for_first_byte) {
    ASSERT_TRUE(transporter_->open());
    std::array<uint8_t, 32> received {};
    const auto begin = std::chrono::steady_clock::now();
    EXPECT_EQ(transporter_->read(received.data(), received.size()), 0);
    EXPECT_LT(std::chrono::steady_clock::now() - begin, std::chrono::milliseconds(500));
}

TEST_F(UartTransporterTest, preserves_every_byte_in_both_directions_with_inherited_flags) {
    struct termios options {};
    ASSERT_EQ(tcgetattr(slave_fd_, &options), 0);
    options.c_iflag |= PARMRK | IGNCR | INLCR | ICRNL | IXON | IXOFF | IXANY | ISTRIP;
    ASSERT_EQ(tcsetattr(slave_fd_, TCSANOW, &options), 0);
    ASSERT_TRUE(transporter_->open());
    ASSERT_EQ(tcgetattr(slave_fd_, &options), 0);
    EXPECT_EQ(
        options.c_iflag & (PARMRK | IGNCR | INLCR | ICRNL | IXON | IXOFF | IXANY | ISTRIP),
        0U
    );
    EXPECT_EQ(cfgetispeed(&options), B921600);
    EXPECT_EQ(options.c_cflag & (PARENB | CSTOPB | CRTSCTS), 0U);
    EXPECT_EQ(options.c_cflag & CSIZE, static_cast<tcflag_t>(CS8));

    std::array<uint8_t, 256> bytes {};
    for (size_t i = 0; i < bytes.size(); ++i) {
        bytes[i] = static_cast<uint8_t>(i);
    }
    ASSERT_EQ(::write(master_fd_, bytes.data(), bytes.size()), static_cast<ssize_t>(bytes.size()));
    std::array<uint8_t, 256> received {};
    ASSERT_EQ(transporter_->read(received.data(), received.size()), static_cast<int>(bytes.size()));
    EXPECT_EQ(received, bytes);

    ASSERT_EQ(transporter_->write(bytes.data(), bytes.size()), static_cast<int>(bytes.size()));
    struct pollfd readable {
        master_fd_, POLLIN, 0
    };
    ASSERT_EQ(::poll(&readable, 1, 1000), 1);
    received.fill(0);
    ASSERT_EQ(
        ::read(master_fd_, received.data(), received.size()),
        static_cast<ssize_t>(bytes.size())
    );
    EXPECT_EQ(received, bytes);
}

TEST_F(UartTransporterTest, rejects_unsupported_baud_rate) {
    qd::serial_driver::UartTransporter unsupported(ptsname(master_fd_), 12345);
    EXPECT_FALSE(unsupported.open());
    EXPECT_FALSE(unsupported.isOpen());
    EXPECT_EQ(unsupported.errorMessage(), "Unsupported baud rate");
}

TEST_F(UartTransporterTest, exchanges_real_40_byte_commands_and_fragmented_32_byte_feedback) {
    qd::serial_driver::protocol::ProtocolInfantry protocol(ptsname(master_fd_), 921600, false);
    rm_interfaces::msg::GimbalCmd command;
    command.reference_valid = true;
    command.fire_advice = true;
    command.id = "3";
    command.yaw = 0.5;
    command.pitch = -0.25;
    command.distance = 1.25;
    command.target_v_yaw = 0.125;
    command.yaw_vel_rad_s = 1.0;
    command.pitch_vel_rad_s = -1.0;
    command.yaw_acc_rad_s2 = 2.0;
    command.pitch_acc_rad_s2 = -2.0;
    const std::array<uint8_t, 40> expected { 0xfe, 0x01, 0x3f, 0x00, 0x00, 0x00, 0xbe, 0x80,
                                             0x00, 0x00, 0x3f, 0xa0, 0x00, 0x00, 0x03, 0x3e,
                                             0x00, 0x00, 0x00, 0x01, 0x00, 0x00, 0x3f, 0x80,
                                             0x00, 0x00, 0xbf, 0x80, 0x00, 0x00, 0x40, 0x00,
                                             0x00, 0x00, 0xc0, 0x00, 0x00, 0x00, 0x00, 0x0d };
    protocol.send(command);
    struct pollfd readable {
        master_fd_, POLLIN, 0
    };
    ASSERT_EQ(::poll(&readable, 1, 1000), 1);
    std::array<uint8_t, 40> received {};
    ASSERT_EQ(
        ::read(master_fd_, received.data(), received.size()),
        static_cast<ssize_t>(received.size())
    );
    EXPECT_EQ(received, expected);

    const std::array<uint8_t, 32> feedback { 0xfe, 0x01, 0xbe, 0x00, 0x00, 0x00, 0x3e, 0x80,
                                             0x00, 0x00, 0x3f, 0x80, 0x00, 0x00, 0x41, 0x80,
                                             0x00, 0x00, 0xff, 0x0d, 0x11, 0x13, 0x3f, 0x00,
                                             0x00, 0x00, 0xbf, 0x00, 0x00, 0x00, 0x93, 0x0d };
    ASSERT_EQ(::write(master_fd_, feedback.data(), 7), 7);
    rm_interfaces::msg::SerialReceiveData decoded;
    EXPECT_FALSE(protocol.receive(decoded));
    ASSERT_EQ(
        ::write(master_fd_, feedback.data() + 7, feedback.size() - 7),
        static_cast<ssize_t>(feedback.size() - 7)
    );
    ASSERT_TRUE(protocol.receive(decoded));
    EXPECT_FLOAT_EQ(decoded.roll, -0.125f);
    EXPECT_FLOAT_EQ(decoded.pitch, 0.25f);
    EXPECT_FLOAT_EQ(decoded.yaw, 1.0f);
    EXPECT_EQ(decoded.mcu_timestamp, 0xff0d1113U);
    EXPECT_EQ(protocol.get_pose_timing_byte(), 0x93);
}

} // namespace

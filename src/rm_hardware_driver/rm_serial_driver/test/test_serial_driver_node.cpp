#include <fcntl.h>
#include <stdlib.h>
#include <unistd.h>

#include <array>
#include <chrono>
#include <memory>
#include <thread>

#include "rm_serial_driver/serial_driver_node.hpp"
#include "gtest/gtest.h"

namespace {

class SerialDriverNodeTest: public ::testing::Test {
protected:
    /** @brief 为节点集成测试创建 ROS 上下文和电控侧伪终端。 */
    void SetUp() override {
        rclcpp::init(0, nullptr);
        master_fd_ = posix_openpt(O_RDWR | O_NOCTTY);
        ASSERT_GE(master_fd_, 0);
        ASSERT_EQ(grantpt(master_fd_), 0);
        ASSERT_EQ(unlockpt(master_fd_), 0);
    }

    /** @brief 关闭测试资源，使断言提前返回时也能清理 ROS 上下文。 */
    void TearDown() override {
        rclcpp::shutdown();
        if (master_fd_ >= 0) {
            ::close(master_fd_);
        }
    }

    int master_fd_ = -1;
};

TEST_F(SerialDriverNodeTest, receives_without_mode_services_and_destroys_while_uart_is_idle) {
    rclcpp::NodeOptions options;
    options.arguments({ "--ros-args", "-r", "__ns:=/serial_link_test" });
    options.parameter_overrides({ rclcpp::Parameter("port_name", ptsname(master_fd_)),
                                  rclcpp::Parameter("protocol", "infantry") });
    auto node = std::make_shared<qd::serial_driver::SerialDriverNode>(options);
    auto observer = std::make_shared<rclcpp::Node>("serial_test_observer", "/serial_link_test");
    unsigned count = 0;
    float last_yaw = 0.0f;
    auto subscription = observer->create_subscription<rm_interfaces::msg::SerialReceiveData>(
        "serial/receive",
        rclcpp::SensorDataQoS(),
        [&](rm_interfaces::msg::SerialReceiveData::ConstSharedPtr message) {
            ++count;
            last_yaw = message->yaw;
            EXPECT_EQ(message->mode, 1);
        }
    );
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(node);
    executor.add_node(observer);
    const auto wait_until = [&](const auto& ready) {
        const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(3);
        while (!ready() && std::chrono::steady_clock::now() < deadline) {
            executor.spin_some();
            std::this_thread::sleep_for(std::chrono::milliseconds(5));
        }
        return ready();
    };
    ASSERT_TRUE(wait_until([&] { return subscription->get_publisher_count() > 0; }));
    EXPECT_EQ(node->get_parameter("baud_rate").as_int(), 921600);

    std::array<uint8_t, 32> feedback {};
    feedback[0] = 0xfe;
    feedback[1] = 1;
    feedback[10] = 0x3f;
    feedback[11] = 0x80;
    feedback[30] = 0x80;
    feedback[31] = 0x0d;
    ASSERT_EQ(::write(master_fd_, feedback.data(), 8), 8);
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
    ASSERT_EQ(
        ::write(master_fd_, feedback.data() + 8, feedback.size() - 8),
        static_cast<ssize_t>(feedback.size() - 8)
    );
    ASSERT_TRUE(wait_until([&] { return count >= 1; }));
    feedback[21] = 10;
    ASSERT_EQ(
        ::write(master_fd_, feedback.data(), feedback.size()),
        static_cast<ssize_t>(feedback.size())
    );
    ASSERT_TRUE(wait_until([&] { return count >= 2; }));
    EXPECT_FLOAT_EQ(last_yaw, 1.0f);

    executor.remove_node(node);
    const auto begin = std::chrono::steady_clock::now();
    node.reset();
    EXPECT_LT(std::chrono::steady_clock::now() - begin, std::chrono::milliseconds(500));
    EXPECT_TRUE(rclcpp::ok());
}

} // namespace

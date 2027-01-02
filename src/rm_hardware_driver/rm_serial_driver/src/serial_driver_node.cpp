// Created by Chengfu Zou on 2023.7.1
// Copyright (C) FYT Vision Group. All rights reserved.
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include "rm_serial_driver/serial_driver_node.hpp"

#include <tf2/LinearMath/Matrix3x3.h>
// std
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <memory>
#include <optional>
#include <thread>
// ros2
#include <Eigen/Geometry>
#include <rclcpp/rclcpp.hpp>
// project
#include "rm_serial_driver/uart_transporter.hpp"
#include "rm_utils/angle_units.hpp"
#include "rm_utils/logger/log.hpp"
#include "rm_utils/math/utils.hpp"

namespace qd::serial_driver {
namespace {
using SteadyClock = std::chrono::steady_clock;

/** @brief 仅由串口接收线程写入，按单调时钟分窗统计，避免逐包输出。 */
struct FeedbackStats {
    size_t decoded = 0;
    size_t same_tick = 0;
    size_t changed_pose = 0;
    size_t zero = 0;
    size_t reordered = 0;
    size_t restarted = 0;
    size_t fallback = 0;
    size_t repeated_stamp = 0;
    size_t backward_stamp = 0;
    double max_gap_ms = 0;
    double max_abs_age_ms = 0;
    double max_rx_to_tf_ms = 0;

    void report(double elapsed_ms) const {
        FYT_INFO(
            "serial_driver",
            "Feedback {:.0f} ms: decoded={} same_tick={} changed_pose={} "
            "zero={} reordered={} restarted={} fallback={} stamp_equal={} stamp_back={} "
            "max_ms(gap={:.2f} abs_rx_stamp={:.2f} rx_to_gimbal_tf={:.2f})",
            elapsed_ms, decoded, same_tick, changed_pose, zero, reordered, restarted,
            fallback, repeated_stamp, backward_stamp, max_gap_ms, max_abs_age_ms, max_rx_to_tf_ms
        );
    }
};

double milliseconds(SteadyClock::duration duration) {
    return std::chrono::duration<double, std::milli>(duration).count();
}
} // namespace

SerialDriverNode::SerialDriverNode(const rclcpp::NodeOptions& options):
    Node("serial_driver", options),
    state_machine_(qd::utils::VisionStateMachine::getInstance()) {
    FYT_REGISTER_LOGGER("serial_driver", "qd2026-log", INFO);

    // Task thread
    listen_thread_ = std::make_unique<std::thread>(&SerialDriverNode::listenLoop, this);
}

void SerialDriverNode::init() {
    FYT_INFO("serial_driver", "Initializing SerialDriverNode!");
    // Init
    target_frame_ = this->declare_parameter("target_frame", "odom");
    child_frame_id_ = this->declare_parameter("child_frame_id", "gimbal_link");
    std::string port_name = this->declare_parameter("port_name", "/dev/ttyUSB0");
    std::string protocol_type = this->declare_parameter("protocol", "infantry");
    bool enable_data_print = this->declare_parameter("enable_data_print", false);
    int baud_rate = this->declare_parameter("baud_rate", 115200);
    // 本机监测端口仅接收，旧驱动不会把这个新参数误作控制端口。
    const auto monitor_port = this->declare_parameter<std::string>("monitor_port", "");
    const auto wire_format = this->declare_parameter<std::string>("wire_format", "");
    // 时间戳没有线路单位标志。只按显式配置解释，同一连接不自动切换。
    using Sync = utils::TimeSynchronizer;
    const bool microseconds = wire_format == "qd24-a5-5a-us";
    if (!microseconds && wire_format != "qd24-a5-5a") {
        FYT_ERROR("serial_driver", "Missing or incompatible wire_format, serial disabled");
        return;
    }
    time_sync_ = Sync(microseconds ? Sync::Unit::Microseconds : Sync::Unit::Milliseconds);
    FYT_INFO("serial_driver", "Feedback format={}, MCU timestamp unit={}",
             wire_format, microseconds ? "us" : "ms");
    const bool publish_feedback = this->declare_parameter("publish_monitor_feedback", false);
    if (publish_feedback && monitor_port.empty()) {
        FYT_ERROR("serial_driver", "Feedback-only mode requires monitor_port, serial disabled");
        return;
    }
    if (!monitor_port.empty()) {
        port_name = monitor_port;
        monitor_only_ = !publish_feedback;
        FYT_WARN("serial_driver", "Monitor only on {}, command subscriptions disabled", port_name);
    }
    // Create Protocol
    protocol_ =
        ProtocolFactory::createProtocol(protocol_type, port_name, baud_rate, enable_data_print);
    if (protocol_ == nullptr) {
        FYT_FATAL("serial_driver", "Failed to create protocol with type: {}", protocol_type);
        rclcpp::shutdown();
        return;
    }
    if (!protocol_->isOpen()) {
        return;
    }
    FYT_INFO(
        "serial_driver",
        "Protocol has been created with type: {}, port: {}",
        protocol_type,
        port_name
    );

    // Subscriptions
    if (monitor_only_) {
        FYT_INFO("serial_driver", "Monitoring frame validity only, no control or TF output");
        return;
    }
    if (monitor_port.empty()) {
        subscriptions_ = protocol_->getSubscriptions(this->shared_from_this());
        for (auto sub: subscriptions_) {
            FYT_INFO("serial_driver", "Subscribe to topic: {}", sub->get_topic_name());
        }
    } else {
        FYT_INFO("serial_driver", "Publishing feedback and TF without serial commands");
    }
    // Publisher
    serial_receive_data_pub_ = this->create_publisher<rm_interfaces::msg::SerialReceiveData>(
        "serial/receive",
        rclcpp::SensorDataQoS()
    );

    // TF broadcaster
    this->declare_parameter("timestamp_offset", 0.0);
    max_timestamp_age_ = this->declare_parameter("max_timestamp_age", 0.200);
    if (!std::isfinite(max_timestamp_age_) || max_timestamp_age_ <= 0.0) {
        FYT_WARN("serial_driver", "Invalid max_timestamp_age, defaulting to 0.200 s");
        max_timestamp_age_ = 0.200;
    }
    tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);

    // Param client
    for (auto client: protocol_->getClients(this->shared_from_this())) {
        std::string name = client->get_service_name();
        set_mode_clients_.emplace(name, client);
        FYT_INFO("serial_driver", "Create client for service: {}", name);
    }

    // Heartbeat
    heartbeat_ = HeartBeatPublisher::create(this);

    FYT_INFO("serial_driver", "SerialDriverNode has been initialized!");
}

SerialDriverNode::~SerialDriverNode() {
    FYT_INFO("serial_driver", "Destroy SerialDriverNode!");
    rclcpp::shutdown();
    if (listen_thread_ != nullptr) {
        listen_thread_->join();
    }
}

void SerialDriverNode::listenLoop() {
    if (protocol_ == nullptr) {
        // Lazy init because shared_from_this() is not available in constructor
        init();
    }

    if (!protocol_ || !protocol_->isOpen()) {
        return;
    }
    auto next_warning = std::chrono::steady_clock::now() + std::chrono::seconds(5);
    size_t misses = 0;
    size_t valid_frames = 0;
    FeedbackStats stats;
    auto window_start = SteadyClock::now();
    SteadyClock::time_point previous_rx {};
    uint32_t previous_tick = 0;
    std::array<float, 3> previous_pose {};
    std::optional<int64_t> previous_stamp;
    while (rclcpp::ok() && protocol_->isOpen()) {
        const auto start = SteadyClock::now();
        if (!monitor_only_ && start - window_start >= std::chrono::seconds(5)) {
            stats.report(milliseconds(start - window_start));
            stats = {};
            window_start = start;
        }
        rm_interfaces::msg::SerialReceiveData receive_data;
        if (protocol_->receive(receive_data)) {
            if (monitor_only_) {
                if (++valid_frames == 1) {
                    FYT_INFO("serial_driver", "First decodable frame received, output remains disabled");
                }
                continue;
            }
            // 三轴共享同一次解算的发布时间。仅在此处对反馈和 TF 加一次固定偏移。
            using State = utils::TimeSynchronizer::State;
            const auto pc_now = this->now();
            const auto rx = SteadyClock::now();
            ++stats.decoded;
            const auto tick = receive_data.mcu_timestamp;
            const std::array<float, 3> pose {
                receive_data.roll, receive_data.pitch, receive_data.yaw
            };
            if (previous_rx != SteadyClock::time_point {}) {
                stats.max_gap_ms = std::max(stats.max_gap_ms, milliseconds(rx - previous_rx));
                if (tick == previous_tick) {
                    ++stats.same_tick;
                    stats.changed_pose += pose != previous_pose;
                }
            }
            previous_rx = rx;
            previous_tick = tick;
            previous_pose = pose;
            stats.zero += tick == 0;
            const auto mapped = time_sync_.map_pose(
                receive_data.mcu_timestamp, pc_now.seconds(), max_timestamp_age_);
            if (mapped.state == State::Reordered) {
                ++stats.reordered;
                continue;
            }
            stats.restarted += mapped.state == State::Restart;
            const double offset = this->get_parameter("timestamp_offset").as_double();
            const double corrected = mapped.seconds + offset;
            auto real_gimbal_time = pc_now;
            if (mapped.state != State::Fallback && std::isfinite(corrected) && corrected >= 0.0
                && std::abs(corrected - pc_now.seconds()) <= max_timestamp_age_) {
                real_gimbal_time = rclcpp::Time(
                    static_cast<int64_t>(std::llround(corrected * 1e9)), pc_now.get_clock_type());
            } else {
                ++stats.fallback;
                RCLCPP_WARN_THROTTLE(
                    get_logger(), *get_clock(), 5000,
                    "Pose timestamp fallback to receive time (tick=%u, offset=%.6f s)",
                    receive_data.mcu_timestamp, offset);
            }

            const auto stamp_ns = real_gimbal_time.nanoseconds();
            if (previous_stamp) {
                stats.repeated_stamp += stamp_ns == *previous_stamp;
                stats.backward_stamp += stamp_ns < *previous_stamp;
            }
            previous_stamp = stamp_ns;
            const double age_ms = (pc_now - real_gimbal_time).seconds() * 1e3;
            stats.max_abs_age_ms = std::max(stats.max_abs_age_ms, std::abs(age_ms));
            FYT_DEBUG(
                "serial_driver",
                " Serial communication delay: {:.2f} ms",
                age_ms
            );

            receive_data.header.stamp = real_gimbal_time;
            receive_data.header.frame_id = target_frame_;

            state_machine_.setVisionMode(
                static_cast<VisionMode>(receive_data.mode)
            ); // 状态机设置识别模式
            for (auto& [service_name, client]: set_mode_clients_) {
                if (client.mode.load() != receive_data.mode && !client.on_waiting.load()) {
                    setMode(client, receive_data.mode);
                }
            }

            geometry_msgs::msg::TransformStamped t;
            t.header.stamp = real_gimbal_time;
            t.header.frame_id = target_frame_;
            t.child_frame_id = child_frame_id_;
            auto roll = receive_data.roll;
            // 电控 pitch 向下为正，与 TF 的 Y 轴旋转方向一致。
            auto pitch = receive_data.pitch;
            auto yaw = receive_data.yaw;
            tf2::Quaternion q;
            q.setRPY(roll, pitch, yaw);
            t.transform.rotation = tf2::toMsg(q);
            tf_broadcaster_->sendTransform(t);
            stats.max_rx_to_tf_ms =
                std::max(stats.max_rx_to_tf_ms, milliseconds(SteadyClock::now() - rx));

            // odom_rectify: 转了roll角后的坐标系
            Eigen::Quaterniond q_eigen(q.w(), q.x(), q.y(), q.z());
            Eigen::Vector3d rpy = utils::getRPY(q_eigen.toRotationMatrix());
            q.setRPY(rpy[0], 0, 0);
            t.header.frame_id = target_frame_;
            t.child_frame_id = target_frame_ + "_rectify";
            tf_broadcaster_->sendTransform(t);

            qd::utils::fillDegreeFields(receive_data);
            serial_receive_data_pub_->publish(
                std::make_unique<rm_interfaces::msg::SerialReceiveData>(std::move(receive_data))
            );

            heartbeat_->publish();
        } else {
            if (!protocol_->isOpen()) {
                return;
            }
            // 半帧已缓存，立即继续接收。无数据时由 UartTransporter::read 的 poll 等待。
            ++misses;
            const auto now = std::chrono::steady_clock::now();
            if (now >= next_warning) {
                FYT_WARN("serial_driver", "No complete valid feedback, unsuccessful reads: {}", misses);
                next_warning = now + std::chrono::seconds(5);
            }
        }
    }
    if (monitor_only_) {
        FYT_INFO("serial_driver", "Monitor stopped, valid frames: {}, incomplete reads: {}", valid_frames, misses);
    }
}

void SerialDriverNode::setMode(SetModeClient& client, const uint8_t mode) {
    using namespace std::chrono_literals;

    std::string service_name = client.ptr->get_service_name();
    // Wait for service
    while (!client.ptr->wait_for_service(1s)) {
        if (!rclcpp::ok()) {
            FYT_ERROR(
                "serial_driver",
                "Interrupted while waiting for the service {}. Exiting.",
                service_name
            );
            return;
        }
        FYT_INFO("serial_driver", "Service {} not available, waiting again...", service_name);
    }
    if (!client.ptr->service_is_ready()) {
        FYT_WARN("serial_driver", "Service: {} is not available!", service_name);
        return;
    }
    // Send request
    auto req = std::make_shared<rm_interfaces::srv::SetMode::Request>();
    req->mode = mode;

    client.on_waiting.store(true);
    auto result = client.ptr->async_send_request(
        req,
        [mode, &client](rclcpp::Client<rm_interfaces::srv::SetMode>::SharedFuture result) {
            client.on_waiting.store(false);
            if (result.get()->success) {
                client.mode.store(mode);
            }
        }
    );
}

} // namespace qd::serial_driver

#include "rclcpp_components/register_node_macro.hpp"
// Register the component with class_loader.
// This acts as a sort of entry point, allowing the component to be discoverable when its library
// is being loaded into a running process.
RCLCPP_COMPONENTS_REGISTER_NODE(qd::serial_driver::SerialDriverNode)

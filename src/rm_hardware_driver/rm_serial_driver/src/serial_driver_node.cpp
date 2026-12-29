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
#include <chrono>
#include <cmath>
#include <cstdint>
#include <limits>
#include <memory>
#include <optional>
#include <thread>
#include <vector>
// ros2
#include <Eigen/Geometry>
#include <rclcpp/rclcpp.hpp>
// project
#include "rm_serial_driver/uart_transporter.hpp"
#include "rm_utils/logger/log.hpp"
#include "rm_utils/math/utils.hpp"

namespace qd::serial_driver {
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
    // Create Protocol
    protocol_ =
        ProtocolFactory::createProtocol(protocol_type, port_name, baud_rate, enable_data_print);
    if (protocol_ == nullptr) {
        FYT_FATAL("serial_driver", "Failed to create protocol with type: {}", protocol_type);
        rclcpp::shutdown();
        return;
    }
    FYT_INFO(
        "serial_driver",
        "Protocol {} on {} expects uint32 mcu_timestamp in us (1 MHz), yaw_age in ms",
        protocol_type,
        port_name
    );

    // Subscriptions
    subscriptions_ = protocol_->getSubscriptions(this->shared_from_this());
    for (auto sub: subscriptions_) {
        FYT_INFO("serial_driver", "Subscribe to topic: {}", sub->get_topic_name());
    }
    // Publisher
    serial_receive_data_pub_ = this->create_publisher<rm_interfaces::msg::SerialReceiveData>(
        "serial/receive",
        rclcpp::SensorDataQoS()
    );
    yaw_data_age_pub_ = this->create_publisher<std_msgs::msg::Float64>(
        "serial/yaw_data_age_ms", rclcpp::SensorDataQoS()
    );

    // TF broadcaster
    timestamp_offset_ = this->declare_parameter("timestamp_offset", 0.0);
    max_timestamp_age_ = this->declare_parameter("max_timestamp_age", 0.2);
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

    auto last_receive_time = std::chrono::steady_clock::now();
    auto last_warning_time = last_receive_time - std::chrono::seconds(1);
    using Sync = utils::TimeSynchronizer;
    using Status = Sync::Status;
    using namespace std::chrono;
    TimestampUnitCheck unit_check;
    std::vector<protocol::FeedbackSample> batch;
    batch.reserve(8);
    const int64_t max_age_ns = std::isfinite(max_timestamp_age_) && max_timestamp_age_ > 0
        && max_timestamp_age_ < 1e9 ? std::llround(max_timestamp_age_ * 1e9) : 0;
    std::optional<int64_t> last_tf_ns;
    while (rclcpp::ok()) {
        if (!protocol_->receive_batch(batch)) {
            const auto now = std::chrono::steady_clock::now();
            const auto error_message = protocol_->getErrorMessage();
            // 分段数据尚未拼成完整帧时继续接收，避免固定休眠造成串口积压。
            if ((!error_message.empty() || now - last_receive_time >= std::chrono::seconds(1))
                && now - last_warning_time >= std::chrono::seconds(1))
            {
                FYT_WARN(
                    "serial_driver",
                    "No valid serial feedback for {:.3f}s; transport status: {}",
                    std::chrono::duration<double>(now - last_receive_time).count(),
                    error_message.empty() ? "no transport error reported" : error_message
                );
                last_warning_time = now;
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
            continue;
        }

        // 同一次 read 只取一对主机时钟。有效快照参与回推，模式和裁判信息逐帧处理。
        const auto before = steady_clock::now();
        const auto pc_now = this->now();
        last_receive_time = before + (steady_clock::now() - before) / 2;
        Sync::Batch timing {
            pc_now.nanoseconds(),
            duration_cast<nanoseconds>(last_receive_time.time_since_epoch()).count(),
            true,
            max_age_ns
        };
        for (const auto& sample: batch) {
            if (decode_pose_data_age(sample.timing_byte).valid) {
                timing.include(sample.data.mcu_timestamp);
            }
        }
        timestamp_offset_ = this->get_parameter("timestamp_offset").as_double();
        for (auto& sample: batch) {
            auto& receive_data = sample.data;
            const auto pose_age = decode_pose_data_age(sample.timing_byte);
            auto status = Status::INVALID;
            auto stamp = pc_now;
            if (pose_age.valid) {
                if (unit_check.looks_like_ms(receive_data.mcu_timestamp, last_receive_time)) {
                    FYT_WARN(
                        "serial_driver",
                        "MCU timestamp rate looks like ms. Expected us, check firmware "
                        "and send the low 32 bits of the sample time without dividing by 1000."
                    );
                }
                const auto result = time_sync_.observe(receive_data.mcu_timestamp, timing);
                status = result.status;
                if (result.accepted()) {
                    const double age = (timing.wall_ns - result.stamp_ns) * 1e-9 - timestamp_offset_;
                    if (!std::isfinite(age) || std::abs(age) > max_timestamp_age_) {
                        status = Status::STALE;
                    } else {
                        const int64_t corrected =
                            result.stamp_ns + std::llround(timestamp_offset_ * 1e9);
                        if (corrected < 0) {
                            status = Status::STALE;
                        } else if (last_tf_ns && corrected <= *last_tf_ns
                                   && status != Status::RESET) {
                            status = Status::OUT_OF_ORDER;
                        } else {
                            stamp = rclcpp::Time(corrected, pc_now.get_clock_type());
                            last_tf_ns = corrected;
                        }
                    }
                }
            }
            if (status == Status::STALE && !timestamp_fallback_active_) {
                FYT_WARN("serial_driver", "Stale MCU pose, waiting for a fresh timestamp");
                timestamp_fallback_active_ = true;
            }
            receive_data.pose_sync_status = static_cast<uint8_t>(status);
            receive_data.pose_valid = status == Status::NORMAL || status == Status::RESET;
            receive_data.pose_stamp_fallback = status == Status::STALE;
            if (receive_data.pose_valid) {
                timestamp_fallback_active_ = false;
            }
            receive_data.mcu_stamp_valid = true;
            receive_data.header.stamp = stamp;
            receive_data.header.frame_id = target_frame_;

            std_msgs::msg::Float64 pose_age_msg;
            pose_age_msg.data = pose_age.supported
                ? static_cast<double>(pose_age.milliseconds)
                : std::numeric_limits<double>::quiet_NaN();
            yaw_data_age_pub_->publish(pose_age_msg);

            state_machine_.setVisionMode(
                static_cast<VisionMode>(receive_data.mode)
            ); // 状态机设置识别模式
            for (auto& [service_name, client]: set_mode_clients_) {
                if (client.mode.load() != receive_data.mode && !client.on_waiting.load()) {
                    setMode(client, receive_data.mode);
                }
            }

            if (receive_data.pose_valid && !receive_data.pose_stamp_fallback) {
                geometry_msgs::msg::TransformStamped t;
                // 两路 TF 和串口反馈共用校正后的采样时间，不能再次扣除 yaw_age。
                t.header = receive_data.header;
                t.child_frame_id = child_frame_id_;
                auto roll = receive_data.roll;
                // 电控 pitch 向下为正，与 TF 的 Y 轴旋转方向一致。
                auto pitch = receive_data.pitch;
                auto yaw = receive_data.yaw;
                tf2::Quaternion q;
                q.setRPY(roll, pitch, yaw);
                t.transform.rotation = tf2::toMsg(q);
                tf_broadcaster_->sendTransform(t);

                // odom_rectify: 转了roll角后的坐标系
                Eigen::Quaterniond q_eigen(q.w(), q.x(), q.y(), q.z());
                Eigen::Vector3d rpy = utils::getRPY(q_eigen.toRotationMatrix());
                q.setRPY(rpy[0], 0, 0);
                t.child_frame_id = target_frame_ + "_rectify";
                tf_broadcaster_->sendTransform(t);
            }

            serial_receive_data_pub_->publish(
                std::make_unique<rm_interfaces::msg::SerialReceiveData>(std::move(receive_data))
            );

            heartbeat_->publish();
        }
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

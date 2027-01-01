// Created by Chengfu Zou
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

#include "rm_serial_driver/protocol/infantry_protocol.hpp"
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <ios>
#include <iostream>
#include <rclcpp/clock.hpp>
#include <rclcpp/time.hpp>
#include <rm_utils/logger/log.hpp>

namespace qd::serial_driver::protocol {
ProtocolInfantry::ProtocolInfantry(std::string_view port_name, int speed, bool enable_data_print) {
    auto uart_transporter = std::make_shared<UartTransporter>(std::string(port_name), speed);
    packet_tool_ = std::make_shared<FixedPacketTool<24>>(uart_transporter);
    packet_tool_->enbaleDataPrint(enable_data_print);
}

void ProtocolInfantry::send(const rm_interfaces::msg::GimbalCmd& data) {
    sendCommand(data, false);
}

void ProtocolInfantry::sendCommand(const rm_interfaces::msg::GimbalCmd& data, bool from_armor) {
    std::unique_lock<std::mutex> lock(send_mutex_);
    const auto frame = encodeGimbalCommand(data);
    FixedPacket<24> packet;
    packet.copyFrom(frame.data());
    if (!packet_tool_->sendPacket(packet)) {
        return;
    }

    // 只记录完整写入返回的时刻。无目标、非法时间戳及回拨均不产生延迟样本。
    const auto& stamp = data.header.stamp;
    if (!clock_ || !std::isfinite(data.distance) || data.distance <= 0.0
        || stamp.sec < 0 || stamp.nanosec >= 1000000000u
        || (stamp.sec == 0 && stamp.nanosec == 0)) {
        return;
    }
    const auto written = clock_->now();
    const double elapsed_ms = (written - rclcpp::Time(stamp, written.get_clock_type())).seconds() * 1e3;
    if (elapsed_ms < 0.0) {
        return;
    }
    const auto now = std::chrono::steady_clock::now();
    const bool sample = from_armor && now >= next_send_debug_;
    if (sample) {
        next_send_debug_ = now + std::chrono::milliseconds(100);
    }
    lock.unlock();
    if (sample && send_debug_pub_ && send_debug_pub_->get_subscription_count() > 0) {
        rm_interfaces::msg::SerialSendDebug debug;
        debug.header = data.header;
        debug.write_return_stamp = written;
        debug.predict_to_send_ms = elapsed_ms;
        send_debug_pub_->publish(debug);
    }
    FYT_DEBUG("serial_driver", "Latency(predict to send): {:.2f} ms", elapsed_ms);
}

bool ProtocolInfantry::receive(rm_interfaces::msg::SerialReceiveData& data) {
    FixedPacket<24> packet;
    if (!packet_tool_->recvPacket(packet)) {
        return false;
    }
    ReceivePacket frame{};
    std::copy_n(packet.buffer(), frame.size(), frame.begin());
    return decodeFeedback(frame, data);
}

std::vector<rclcpp::SubscriptionBase::SharedPtr>
ProtocolInfantry::getSubscriptions(rclcpp::Node::SharedPtr node) {
    clock_ = node->get_clock();
    send_debug_pub_ = node->create_publisher<rm_interfaces::msg::SerialSendDebug>(
        "serial/armor_send_debug", rclcpp::SensorDataQoS().keep_last(1));
    auto sub1 = node->create_subscription<rm_interfaces::msg::GimbalCmd>(
        "armor_solver/cmd_gimbal",
        rclcpp::SensorDataQoS(),
        [this](const rm_interfaces::msg::GimbalCmd::ConstSharedPtr msg) {
            this->sendCommand(*msg, true);
        }
    );
    auto sub2 = node->create_subscription<rm_interfaces::msg::GimbalCmd>(
        "rune_solver/cmd_gimbal",
        rclcpp::SensorDataQoS(),
        [this](const rm_interfaces::msg::GimbalCmd::ConstSharedPtr msg) { this->send(*msg); }
    );
    return { sub1, sub2 };
}

std::vector<rclcpp::Client<rm_interfaces::srv::SetMode>::SharedPtr>
ProtocolInfantry::getClients(rclcpp::Node::SharedPtr node) const {
    auto client1 = node->create_client<rm_interfaces::srv::SetMode>(
        "armor_detector/set_mode",
        rmw_qos_profile_services_default
    );
    auto client2 = node->create_client<rm_interfaces::srv::SetMode>(
        "armor_solver/set_mode",
        rmw_qos_profile_services_default
    );
    auto client3 = node->create_client<rm_interfaces::srv::SetMode>(
        "rune_detector/set_mode",
        rmw_qos_profile_services_default
    );
    auto client4 = node->create_client<rm_interfaces::srv::SetMode>(
        "rune_solver/set_mode",
        rmw_qos_profile_services_default
    );
    return { client1, client2, client3, client4 };
}

} // namespace qd::serial_driver::protocol

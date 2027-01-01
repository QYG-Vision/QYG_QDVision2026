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

#ifndef SERIAL_DRIVER_INFANTRY_PROTOCOL_HPP_
#define SERIAL_DRIVER_INFANTRY_PROTOCOL_HPP_

#include "rm_serial_driver/protocol.hpp"
#include "rm_interfaces/msg/serial_send_debug.hpp"
#include <chrono>

namespace qd::serial_driver::protocol {
// 步兵通信协议
class ProtocolInfantry : public Protocol {
public:
  explicit ProtocolInfantry(std::string_view port_name, int speed, bool enable_data_print);

  ~ProtocolInfantry() = default;

  void send(const rm_interfaces::msg::GimbalCmd &data) override;

  bool receive(rm_interfaces::msg::SerialReceiveData &data) override;

  std::vector<rclcpp::SubscriptionBase::SharedPtr> getSubscriptions(
    rclcpp::Node::SharedPtr node) override;

  std::vector<rclcpp::Client<rm_interfaces::srv::SetMode>::SharedPtr> getClients(
    rclcpp::Node::SharedPtr node) const override;

  bool isOpen() const override { return packet_tool_->isOpen(); }
  std::string getErrorMessage() override { return packet_tool_->getErrorMessage(); }

private:
  void sendCommand(const rm_interfaces::msg::GimbalCmd &data, bool from_armor);
  rclcpp::Publisher<rm_interfaces::msg::SerialSendDebug>::SharedPtr send_debug_pub_;
  rclcpp::Clock::SharedPtr clock_;
  std::chrono::steady_clock::time_point next_send_debug_{};
  FixedPacketTool<24>::SharedPtr packet_tool_;
};
}  // namespace qd::serial_driver::protocol

#endif  // SERIAL_DRIVER_INFANTRY_PROTOCOL_HPP_

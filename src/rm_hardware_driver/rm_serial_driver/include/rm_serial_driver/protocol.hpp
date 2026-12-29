// Created by Chengfu Zou on 2023.7.6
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

#ifndef SERIAL_DRIVER_PROTOCOL_HPP_
#define SERIAL_DRIVER_PROTOCOL_HPP_

// std
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <map>
#include <memory>
#include <set>
#include <string>
#include <string_view>
#include <utility>
#include <vector>
// ros2
#include <geometry_msgs/msg/twist.hpp>
#include <rclcpp/rclcpp.hpp>
// project
#include "rm_interfaces/msg/chassis_cmd.hpp"
#include "rm_interfaces/msg/gimbal_cmd.hpp"
#include "rm_interfaces/msg/serial_receive_data.hpp"
#include "rm_interfaces/srv/set_mode.hpp"
#include "rm_utils/logger/log.hpp"
#include "rm_serial_driver/fixed_packet.hpp"
#include "rm_serial_driver/latency_monitor.hpp"
#include "rm_serial_driver/v2_codec.hpp"
#include "rm_serial_driver/fixed_packet_tool.hpp"
#include "rm_serial_driver/uart_transporter.hpp"

namespace qd::serial_driver::protocol {
/** @brief 一条反馈及其原始年龄字节，批量解码时保留每帧自己的有效状态。 */
struct FeedbackSample {
    rm_interfaces::msg::SerialReceiveData data;
    uint8_t timing_byte = 0;
};

typedef enum : unsigned char { Fire = 0x01, NotFire = 0x00 } FireState;

// Protocol interface
class Protocol {
public:
    virtual ~Protocol() = default;

    // Send gimbal command
    virtual void send(const rm_interfaces::msg::GimbalCmd& data) = 0;

    // Receive data from serial port
    virtual bool receive(rm_interfaces::msg::SerialReceiveData& data) = 0;

    /**
     * @brief 读取一批串口反馈，共用本次读取的主机时间。
     * @param[out] batch 清空后按线路顺序写入本次通过校验的帧。
     * @return 本批是否包含合法反馈。
     */
    bool receive_batch(std::vector<FeedbackSample>& batch) {
        batch.clear();
        return packet_tool_ && packet_tool_->recv_batch([&](const uint8_t* bytes) {
            ReceivePacket frame{};
            std::copy_n(bytes, frame.size(), frame.begin());
            FeedbackSample sample;
            if (!decodeFeedback(frame, sample.data)) {
                return false;
            }
            sample.timing_byte = frame[30];
            batch.push_back(std::move(sample));
            return true;
        });
    }

    /**
     * @brief 获取最近一帧合法反馈中的姿态年龄扩展字节。
     * @return 反馈帧偏移 30 的原始值；0 表示旧协议未提供年龄。
     */
    uint8_t get_pose_timing_byte() const noexcept { return pose_timing_byte_.load(); }

    // Create subscriptions for SerialDriverNode
    virtual std::vector<rclcpp::SubscriptionBase::SharedPtr>
    getSubscriptions(rclcpp::Node::SharedPtr node) = 0;

    // Cretate setMode client for SerialDriverNode
    virtual std::vector<rclcpp::Client<rm_interfaces::srv::SetMode>::SharedPtr>
    getClients(rclcpp::Node::SharedPtr node) const = 0;

    virtual std::string getErrorMessage() = 0;

    using SendPacket = v2::CommandFrame;
    using ReceivePacket = v2::FeedbackFrame;

    uint8_t armor_id_to_uint8(const std::string& id) {
        const auto it = id_unit8_map.find(id);
        if (it != id_unit8_map.end()) {
            return it->second;
        }
        if (warned_unknown_ids_.insert(id).second) {
            FYT_WARN("serial_driver", "Unknown armor id '{}', fallback to 0", id);
        }
        return 0;
    }

    const std::map<std::string, uint8_t> id_unit8_map { { "1", 1 },      { "2", 2 },
                                                         { "3", 3 },      { "4", 4 },
                                                         { "5", 5 },      { "outpost", 6 },
                                                         { "sentry", 7 }, { "base", 8 },
                                                         { "negative", 9 },
                                                         { "0", 0 } };

protected:
    // 三种运行模式均使用同一 32 字节反馈帧。
    FixedPacketTool<32>::SharedPtr packet_tool_;

    /** @brief 在注册指令订阅前初始化本机延迟统计。 */
    void init_latency_monitor(const rclcpp::Node::SharedPtr& node) {
        clock_ = node->get_clock();
        latency_pub_ = node->create_publisher<rm_interfaces::msg::LatencyDebug>(
            "armor_solver/delay", rclcpp::SensorDataQoS()
        );
    }

    /**
     * @brief 按轮腿协议发送指令，仅统计成功提交且编码后有效的自瞄帧。
     * @param data 带本机计时的指令，计时字段不参与编码。
     * @param tool 已打开的串口收发器。
     * @note 由同一互斥回调组串行调用。
     */
    void send_command(const rm_interfaces::msg::GimbalCmd& data, FixedPacketTool<32>& tool) {
        using namespace std::chrono;
        const auto start = steady_clock::now();
        const auto encoded = encodeGimbalCommand(data);
        FixedPacket<40> packet;
        packet.copyFrom(encoded.data());
        if (!tool.sendPacket(packet) || encoded[19] == 0 || !clock_) {
            return;
        }
        const auto end = steady_clock::now();
        const auto sent = clock_->now();
        FYT_DEBUG(
            "serial_driver",
            "Reference lead(send to sample): {:.2f} ms",
            (rclcpp::Time(data.header.stamp) - sent).seconds() * 1e3
        );
        if (latency_pub_->get_subscription_count() == 0) {
            latency_monitor_.reset();
            return;
        }
        const auto start_ns = duration_cast<nanoseconds>(start.time_since_epoch()).count();
        const auto end_ns = duration_cast<nanoseconds>(end.time_since_epoch()).count();
        if (const auto debug = latency_monitor_.record(data, sent, end_ns, start_ns)) {
            latency_pub_->publish(*debug);
        }
    }

    /**
     * @brief 显式编码 V2 规划参考，完整规划未就绪时发送无目标帧。
     * @param data 绝对角（rad）、规划导数（rad/s、rad/s²），同一时刻且符号一致。
     * @return 40 字节 float32 弧度帧。
     */
    SendPacket encodeGimbalCommand(const rm_interfaces::msg::GimbalCmd& data) {
        auto reference = data;
        if (feedback_mode_.load() > 1) {
            reference.reference_valid = false;
        }
        return v2::encode(reference, armor_id_to_uint8(data.id));
    }

    /** @brief 通过完整反馈校验后更新模式，能量机关模式禁止有效规划发送。 */
    bool decodeFeedback(const ReceivePacket& frame, rm_interfaces::msg::SerialReceiveData& data) {
        if (!v2::decode(frame, data)) {
            return false;
        }
        pose_timing_byte_.store(frame[30]);
        feedback_mode_.store(data.mode);
        return true;
    }

private:
    rclcpp::Clock::SharedPtr clock_;
    rclcpp::Publisher<rm_interfaces::msg::LatencyDebug>::SharedPtr latency_pub_;
    LatencyMonitor latency_monitor_;
    std::atomic<uint8_t> feedback_mode_{0};
    std::atomic<uint8_t> pose_timing_byte_{0};
    std::set<std::string> warned_unknown_ids_;
};

} // namespace qd::serial_driver::protocol

#endif // SERIAL_DRIVER_PROTOCOLS_HPP_

// Copyright (C) 2021 RoboMaster-OSS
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
//
// Additional modifications and features by Chengfu Zou, 2023.
//
// Copyright (C) FYT Vision Group. All rights reserved.

#ifndef SERIAL_DRIVER_FIXED_PACKET_TOOL_HPP_
#define SERIAL_DRIVER_FIXED_PACKET_TOOL_HPP_

// std
#include <array>
#include <iostream>
#include <memory>
#include <mutex>
#include <queue>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>
// project
#include "rm_serial_driver/fixed_packet.hpp"
#include "rm_serial_driver/transporter_interface.hpp"
#include "rm_utils/logger/log.hpp"

namespace qd::serial_driver {

template <int capacity = 16>
class FixedPacketTool {
public:
  using SharedPtr = std::shared_ptr<FixedPacketTool>;
  FixedPacketTool() = delete;
  explicit FixedPacketTool(std::shared_ptr<TransporterInterface> transporter)
  : transporter_(transporter) {
    if (!transporter) {
      throw std::invalid_argument("transporter is nullptr");
    }
    FYT_REGISTER_LOGGER("serial_driver", "qd2026-log", INFO);
    // 首次读写前先打开设备，避免对无效描述符读写后才触发重连。
    if (!transporter_->isOpen() && !transporter_->open()) {
      FYT_WARN("serial_driver", "Failed to open transporter: {}", transporter_->errorMessage());
    }
  }

  ~FixedPacketTool() { enbaleRealtimeSend(false); }

  bool isOpen() { return transporter_->isOpen(); }
  void enbaleRealtimeSend(bool enable);
  void enbaleDataPrint(bool enable) { use_data_print_ = enable; }
  bool sendPacket(const FixedPacket<capacity> &packet);
  /** @brief 通过同一串口发送不同于接收帧长的固定帧。 */
  template <int send_capacity>
  bool sendPacket(const FixedPacket<send_capacity>& packet) {
    if (transporter_->write(packet.buffer(), send_capacity) == send_capacity) {
      return true;
    }
    transporter_->close();
    transporter_->open();
    return false;
  }
  bool recvPacket(FixedPacket<capacity> &packet);

  /**
   * @brief 一次读取最多 256 字节，按到达顺序解析其中的所有完整反馈。
   * @param accept 接收候选帧起始指针；通过载荷校验并消费后返回 true。
   * @return 本次是否至少接受一帧。
   * @note 回调期间指针有效。校验失败时仅略过当前帧头，未收齐的尾部保留到下次。
   */
  template <typename Accept>
  bool recv_batch(Accept accept) {
    return read_packets<256>(accept);
  }

  std::string getErrorMessage() { return transporter_->errorMessage(); }

private:
  /**
   * @brief 只执行一次串口读取，单帧接口将读取上限限制为一个帧长。
   * @param accept 校验并接收候选帧的回调。
   * @return 本次是否至少接受一帧。
   */
  template <size_t ReadSize, typename Accept>
  bool read_packets(Accept accept);
  bool checkPacket(uint8_t *tmp_buffer, int recv_len);
  bool simpleSendPacket(const FixedPacket<capacity> &packet);

private:
  std::shared_ptr<TransporterInterface> transporter_;
  // data
  std::vector<uint8_t> recv_buffer_;
  // for realtime sending
  bool use_realtime_send_{false};
  bool use_data_print_{false};
  std::mutex realtime_send_mut_;
  std::unique_ptr<std::thread> realtime_send_thread_;
  std::queue<FixedPacket<capacity>> realtime_packets_;
};

template <int capacity>
bool FixedPacketTool<capacity>::checkPacket(uint8_t *buffer, int recv_len) {
  // 检查长度
  if (recv_len != capacity) {
    return false;
  }
  // 检查帧头，帧尾,
  if ((buffer[0] != 0xfe) || (buffer[capacity - 1] != 0x0d)) {
    return false;
  }
  // TODO(gezp): 检查check_byte(buffer[capacity-2]),可采用异或校验(BCC)
  return true;
}

template <int capacity>
bool FixedPacketTool<capacity>::simpleSendPacket(const FixedPacket<capacity> &packet) {
  if (transporter_->write(packet.buffer(), capacity) == capacity) {
    return true;
  } else {
    // reconnect
    FYT_ERROR("serial_driver", "transporter_->write() failed");
    transporter_->close();
    transporter_->open();
    return false;
  }
}

template <int capacity>
void FixedPacketTool<capacity>::enbaleRealtimeSend(bool enable) {
  if (enable == use_realtime_send_) {
    return;
  }
  if (enable) {
    use_realtime_send_ = true;
    realtime_send_thread_ = std::make_unique<std::thread>([&]() {
      FixedPacket<capacity> packet;
      while (use_realtime_send_) {
        bool empty = true;
        {
          std::lock_guard<std::mutex> lock(realtime_send_mut_);
          empty = realtime_packets_.empty();
          if (!empty) {
            packet = realtime_packets_.front();
            realtime_packets_.pop();
          }
        }
        if (!empty) {
          simpleSendPacket(packet);
        } else {
          std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
      }
    });
  } else {
    use_realtime_send_ = false;
    realtime_send_thread_->join();
    realtime_send_thread_.reset();
  }
}

template <int capacity>
bool FixedPacketTool<capacity>::sendPacket(const FixedPacket<capacity> &packet) {
  if (use_realtime_send_) {
    std::lock_guard<std::mutex> lock(realtime_send_mut_);
    realtime_packets_.push(packet);
    return true;
  } else {
    return simpleSendPacket(packet);
  }
}

template <int capacity>
bool FixedPacketTool<capacity>::recvPacket(FixedPacket<capacity>& packet) {
  // 每次扫描后只可能留下不足一帧的尾部，所以此处最多得到一帧。
  return read_packets<capacity>([&](const uint8_t* bytes) {
    packet.copyFrom(bytes);
    return true;
  });
}

template <int capacity>
template <size_t ReadSize, typename Accept>
bool FixedPacketTool<capacity>::read_packets(Accept accept) {
  std::array<uint8_t, ReadSize> buffer;
  const int recv_len = transporter_->read(buffer.data(), buffer.size());
  if (recv_len > 0) {
    if (use_data_print_) {
      for (int i = 0; i < recv_len; ++i) {
        std::cout << std::hex << static_cast<int>(buffer[i]) << " ";
      }
      std::cout << "\n";
    }
    recv_buffer_.insert(recv_buffer_.end(), buffer.begin(), buffer.begin() + recv_len);
    size_t offset = 0;
    bool accepted = false;
    while (offset + capacity <= recv_buffer_.size()) {
      auto* bytes = recv_buffer_.data() + offset;
      if (checkPacket(bytes, capacity) && accept(bytes)) {
        offset += capacity;
        accepted = true;
      } else {
        ++offset;
      }
    }
    recv_buffer_.erase(recv_buffer_.begin(), recv_buffer_.begin() + offset);
    return accepted;
  }
  if (recv_len < 0) {
    FYT_ERROR("serial_driver", "transporter_->read() failed");
    recv_buffer_.clear();
    transporter_->close();
    transporter_->open();
  }
  return false;
}

using FixedPacketTool16 = FixedPacketTool<16>;
using FixedPacketTool24 = FixedPacketTool<24>;
using FixedPacketTool32 = FixedPacketTool<32>;
using FixedPacketTool64 = FixedPacketTool<64>;

}  // namespace qd::serial_driver

#endif  // SERIAL_DRIVER_FIXED_PACKET_TOOL_HPP_

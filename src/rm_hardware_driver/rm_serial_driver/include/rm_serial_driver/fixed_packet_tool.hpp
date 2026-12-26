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
#include <atomic>
#include <cerrno>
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
    // 每个实例只打开一次。设备失效后保持停用，避免误连其他设备。
    if (!transporter_->isOpen() && !transporter_->open()) {
      faulted_ = true;
      FYT_ERROR("serial_driver", "Serial disabled: {}", transporter_->errorMessage());
    }
  }

  ~FixedPacketTool() { enbaleRealtimeSend(false); }

  bool isOpen() const { return !faulted_ && transporter_->isOpen(); }
  void enbaleRealtimeSend(bool enable);
  void enbaleDataPrint(bool enable) { use_data_print_ = enable; }
  bool sendPacket(const FixedPacket<capacity> &packet);
  bool recvPacket(FixedPacket<capacity> &packet);

  std::string getErrorMessage() { return transporter_->errorMessage(); }

private:
  bool checkPacket(uint8_t *tmp_buffer, int recv_len);
  bool simpleSendPacket(const FixedPacket<capacity> &packet);

private:
  std::shared_ptr<TransporterInterface> transporter_;
  std::atomic<bool> faulted_{false};
  // data
  uint8_t tmp_buffer_[capacity];       // NOLINT
  std::vector<uint8_t> recv_buffer_;
  // for realtime sending
  std::atomic<bool> use_realtime_send_{false};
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
  if ((buffer[0] != 0xa5) || (buffer[capacity - 1] != 0x5a)) {
    return false;
  }
  // TODO(gezp): 检查check_byte(buffer[capacity-2]),可采用异或校验(BCC)
  return true;
}

template <int capacity>
bool FixedPacketTool<capacity>::simpleSendPacket(const FixedPacket<capacity> &packet) {
  if (!isOpen()) {
    return false;
  }
  const int written = transporter_->write(packet.buffer(), capacity);
  if (written == capacity) {
    return true;
  }
  const int write_errno = written < 0 ? errno : 0;
  if (!faulted_.exchange(true)) {
    FYT_ERROR("serial_driver", "Serial write failed or incomplete, I/O disabled until restart "
              "(written={} expected={} errno={})", written, capacity, write_errno);
  }
  return false;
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
  if (!isOpen()) {
    return false;
  }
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
  if (!isOpen()) {
    return false;
  }
  const auto extract = [&]() {
    while (recv_buffer_.size() >= static_cast<size_t>(capacity)) {
      if (checkPacket(recv_buffer_.data(), capacity)) {
        packet.copyFrom(recv_buffer_.data());
        recv_buffer_.erase(recv_buffer_.begin(), recv_buffer_.begin() + capacity);
        return true;
      }
      recv_buffer_.erase(recv_buffer_.begin());
    }
    return false;
  };
  // 完整缓存优先消费，半帧保留到后续 read。
  if (extract()) {
    return true;
  }
  const int recv_len = transporter_->read(tmp_buffer_, capacity);
  if (recv_len > 0) {
    if (use_data_print_) {
      for (int i = 0; i < recv_len; ++i) {
        std::cout << std::hex << static_cast<int>(tmp_buffer_[i]) << " ";
      }
      std::cout << "\n";
    }
    recv_buffer_.insert(recv_buffer_.end(), tmp_buffer_, tmp_buffer_ + recv_len);
    return extract();
  }
  if (recv_len < 0) {
    recv_buffer_.clear();
    if (!faulted_.exchange(true)) {
      FYT_ERROR("serial_driver", "Serial read failed, I/O disabled until restart");
    }
  }
  return false;
}

using FixedPacketTool16 = FixedPacketTool<16>;
using FixedPacketTool32 = FixedPacketTool<32>;
using FixedPacketTool64 = FixedPacketTool<64>;

}  // namespace qd::serial_driver

#endif  // SERIAL_DRIVER_FIXED_PACKET_TOOL_HPP_

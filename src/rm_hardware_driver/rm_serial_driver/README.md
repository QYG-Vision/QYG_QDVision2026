# rm_serial_driver

FYT视觉24赛季串口通信模块

## QD26 步兵协议

收发均为 **24 字节定长单帧**，921600 bit/s，8N1，无流控；帧头 `0xA5`、帧尾 `0x5A`。
每帧包含一次完整指令或反馈，没有分片类型、组序号与多帧组装。

角度为 float32 rad，目标自转速度为 float32 rad/s，距离为 float32 m，弹速为 float32 m/s；
均按 IEEE 754 大端直接编码，不做定点缩放。pitch 向下为正，yaw 向左为正。
时间戳为大端 uint32 微秒计数，标志位与模式保留 uint8。偏移 22（第 23 字节）的预留校验字节填 0，当前无 CRC。

完整字节表、异常组处理与迁移说明见
[infantry-jeson 串口协议](../../../docs/infantry-jeson串口协议_电控对接.md)。电控固件需同步升级。

## qd::SerialDriverNode

串口驱动节点

### 反馈时间戳

当前配置 `wire_format: qd24-a5-5a-us`，启动日志显示 `MCU timestamp unit=us`。旧毫秒固件用
`qd24-a5-5a`。此参数在启动时读取，单位不在线路中传输。新旧固件均使用偏移 18～21 的原始
uint32 计数。微秒模式下 1 ms 对应 1000 个计数，约每 71 分 35 秒回绕。录包时记录所用版本。

2026-12-28 更新步兵 Fight 模式的计时单位。云台板本地 BMI088 的三轴姿态来自
同一次解算，`mcu_timestamp` 记录解算完成后的发布时间（默认 uint32 µs），早于或等于 USB 发包。
原始传感器采样到解算发布的固定时间差包含在待标定偏移中。yaw 无额外 CAN 链路。
串口节点将非零计数交给
[TimeSynchronizer](../../rm_utils/include/rm_utils/time_synchronizer.hpp)，
以接收时刻估算 MCU 计数对应的 ROS 时间，再加上本机的 `timestamp_offset`（秒）。
`/serial/receive` 和对应的 TF 使用同一时间戳。计数为 0 时仍使用接收时刻。

重复计数沿用原映射，正常的 32 位回绕连续展开。孤立逆序包丢弃，连续三帧倒退时
按 MCU 重启重建基准。同步前检查计数跳变，发布前检查补偿后的时刻。任一偏差超过
`max_timestamp_age`（默认 0.200 秒）时用接收时间并限频告警，回退帧不加偏移。
此协议没有单独的 yaw 年龄字段。实车独立验证通过后，`timestamp_offset` 设为
标定程序 `Serial.timeshift_cam_imu` 的相反数，单位均为秒。

### 发布话题

*  `serial/receive` (`rm_interfaces/msg/SerialReceiveData`) - 下位机发送到上位机的数据

`serial/receive.roll/pitch/yaw` 以及串口协议本身仍保持 rad。消息同时提供 `roll_deg`、`pitch_deg`、`yaw_deg` 作为显示用度制副本，TF 和串口编码不会读取这些副本。
*  `tf` (`geometry_msgs/msg/TransformStamped`) - 云台的tf变换
  
### Subscribed Topics

* `armor_solver/cmd_gimbal` (`rm_interfaces/msg/GimbalCmd`) - 自瞄云台控制信息
* `rune_solver/cmd_gimbal` (`rm_interfaces/msg/GimbalCmd`) - 能量机关云台控制信息（infantry/sentry）

### 参数

* `target_frame` (string, default: "odom") - 下位机欧拉角的相对坐标系
* `timestamp_offset` (double, default: 0.0) - tf数据的时间戳补偿
* `port_name` (string, default: "/dev/ttyUART") - 串口设备对应的文件名
* `protocol` (string, default: "infantry") - 协议类型
* `enable_data_print` (bool, default: false) - 是否打印串口读出的原始数据

## qd::VirtualSerial

仿真串口驱动节点

### 发布话题

*  `serial/receive` (`rm_interfaces/msg/SerialReceiveData`) - 下位机发送到上位机的数据（固定数据）
*  `tf` (`geometry_msgs/msg/TransformStamped`) - 云台的tf变换（固定数据）
  
### 参数

* `pitch` (double, default: 0.0) - 固定的 pitch，rad
* `yaw` (double, default: 0.0) - 固定的 yaw，rad
* `vision_mode` (int, default: 0) - 视觉模式 

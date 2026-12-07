# rm_serial_driver

FYT视觉24赛季串口通信模块

## QD26 V2/V3 协议

UART 默认 921600 bit/s，8N1；视觉发送 40 字节，接收 V3 32 字节状态帧，帧头 `0xFE`，帧尾 `0x0D`。
所有物理量均为大端 IEEE 754 float32 直接值，不乘除 100。角度使用 rad，角速度使用 rad/s，
角加速度使用 rad/s²，距离为 m，弹速为 m/s；pitch 向下为正，yaw 向左为正。
四个规划导数和两个实际角速度全部保留，模式、编号、标志位及 uint32 毫秒时间戳仍为整数。

装甲板已接入 MPC；`reference_valid=true` 且字段合法时发送有效 p/v/a。
无效时发送 `target_state=0`、开火建议 0、距离 −1 m、角度与运动字段为 0。
可查看 ROS 字段 `reference_status` 区分弹道失败、目标非法和规划失败。
能量机关入口和模式 2～5 均禁止有效参考。V1 不兼容，不进行协商或回退。

反馈通过 `serial/receive` 发布实际角速度；非法模式及 NaN/Inf 整帧拒绝。
MCU 毫秒时间戳映射支持回绕，0 也是合法 tick，重复快照保持原时间。
完整协议见 [电控对接协议](../../../infantry-cwr串口协议_电控对接.md)。

反馈帧偏移 30（第 31 字节）是姿态年龄扩展：`0x00` 表示旧协议，
`0x80`～`0xFE` 表示组包时 INS 快照年龄 0～126 ms，`0xFF` 表示姿态无效或
年龄超限，`0x01`～`0x7F` 为保留值并拒绝整帧。`mcu_timestamp` 已经是
roll、pitch、yaw 和实际角速度共享的快照源时刻，因此 TF 直接使用同步后的
`mcu_timestamp`，不会再次减去年龄。
重复发送同一快照时保留相同的 ROS 消息时间，但不重复广播同时间戳 TF。

串口使用原始二进制模式，清除继承的字符映射、转义和软件流控；无数据时读取在 100 ms
内超时返回，节点卸载可停止接收线程。模式服务未启动时继续接收反馈，在后续帧重试服务请求。

## qd::SerialDriverNode

串口驱动节点

### 发布话题

*  `serial/receive` (`rm_interfaces/msg/SerialReceiveData`) - 下位机发送到上位机的数据
*  `serial/yaw_data_age_ms` (`std_msgs/msg/Float64`) - 组包时姿态快照年龄，单位 ms；NaN 为旧协议，127 为无效
*  `tf` (`geometry_msgs/msg/TransformStamped`) - 云台的tf变换
  
### Subscribed Topics

* `armor_solver/cmd_gimbal` (`rm_interfaces/msg/GimbalCmd`) - 装甲板参考
* `rune_solver/cmd_gimbal` (`rm_interfaces/msg/GimbalCmd`) - 步兵/哨兵入口只发送无效参考

### 参数

* `target_frame` (string, default: "odom") - 下位机欧拉角的相对坐标系
* `timestamp_offset` (double, default: 0.0) - tf数据的时间戳补偿
* `port_name` (string, default: "/dev/ttyUSB0") - 串口设备对应的文件名
* `baud_rate` (int, default: 921600) - 串口波特率，必须与电控一致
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

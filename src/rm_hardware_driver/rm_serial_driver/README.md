# rm_serial_driver

FYT视觉24赛季串口通信模块

## QD26 V2/V3 协议

UART 默认 921600 bit/s，8N1；视觉发送 40 字节，接收 V3 32 字节状态帧，帧头 `0xFE`，帧尾 `0x0D`。
所有物理量均为大端 IEEE 754 float32 直接值，不乘除 100。角度使用 rad，角速度使用 rad/s，
角加速度使用 rad/s²，距离为 m，弹速为 m/s；pitch 向下为正，yaw 向左为正。
四个规划导数和两个实际角速度全部保留，模式、编号、标志位及 uint32 微秒时间戳仍为整数。

装甲板已接入 MPC；`reference_valid=true` 且字段合法时发送有效 p/v/a。
无效时发送 `target_state=0`、开火建议 0、距离 −1 m、角度与运动字段为 0。
可查看 ROS 字段 `reference_status` 区分弹道失败、目标非法和规划失败。
能量机关入口和模式 2～5 均禁止有效参考。V1 不兼容，不进行协商或回退。

反馈通过 `serial/receive` 发布实际角速度；非法模式及 NaN/Inf 整帧拒绝。
反馈偏移 18～21 为大端 uint32 微秒计数，`mcu_timestamp` 保留原值。约每 71 分 35 秒回绕，
0 也是合法计数。启动时检查有效快照的计数速率。若接近每秒 1000 次，驱动会告警并提示
核对电控固件，仍按微秒解析。当前分支的 `infantry` 和 `hero` 均采用同一 40/32 字节协议。
完整协议见 [电控对接协议](../../../infantry-cwr串口协议_电控对接.md)。

反馈帧偏移 30（第 31 字节）是姿态年龄扩展：`0x00` 表示旧协议，
`0x80`～`0xFE` 表示组包时 INS 快照年龄 0～126 ms，`0xFF` 表示姿态无效或
年龄超限，`0x01`～`0x7F` 为保留值并拒绝整帧。`mcu_timestamp` 已经是
roll、pitch、yaw 和实际角速度共享的快照源时刻。新的有效快照在 `serial/receive` 和
两路 TF 中共用校正后的时间戳，不再减去年龄。重复快照保留相同采样时间，
无效姿态和重复快照只发串口反馈与诊断，不发 TF。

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
* `timestamp_offset` (double, default: 0.0) - 反馈与两路 TF 的时间补偿，单位秒，当前轮腿配置为 +0.004 s
* `max_timestamp_age` (double, default: 0.2) - 校正后时间与 PC 接收时间偏差超过此秒数时，回退至接收时间并置 `pose_stamp_fallback`
* `port_name` (string, default: "/dev/ttyUSB0") - 串口设备路径，当前轮腿配置为 `/dev/ttyACM0`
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

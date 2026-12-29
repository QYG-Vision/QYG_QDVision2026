# rm_serial_driver

FYT视觉24赛季串口通信模块

## QD26 哨兵协议

串口驱动只保留哨兵协议，不再提供英雄、步兵或空中机器人协议选择。UART 默认
921600 bit/s，8N1；视觉发送 40 字节，接收 45 字节，帧头 `0xFE`，帧尾 `0x0D`。
浮点量均为大端 IEEE 754 float32 直接值，不乘除 100。角度使用 rad，角速度使用 rad/s，
角加速度使用 rad/s²，距离为 m，弹速为 m/s；pitch 向下为正，yaw 向左为正。
四个规划导数和两个实际角速度全部保留，模式、编号、标志位及 uint32 微秒时间戳仍为整数。

装甲板已接入 MPC；`reference_valid=true` 且字段合法时发送有效 p/v/a。
无效时发送 `target_state=0`、开火建议 0、距离 −1 m、角度与运动字段为 0。
可查看 ROS 字段 `reference_status` 区分弹道失败、目标非法和规划失败。
能量机关入口和模式 2～5 均禁止有效参考。V1 不兼容，不进行协商或回退。

拨弹速度使用偏移 20 的 uint8，范围 0～20 发/s。有效参考也允许零速，开火建议单独传递。
反馈偏移 42～43 为大端 uint16 `heat_age_ms`，表示电控收到最近有效 0x0202 到组包的毫秒数，0xFFFF 表示未知。
反馈通过 `serial/receive` 发布实际角速度；非法模式及 NaN/Inf 整帧拒绝。
反馈偏移 22～25 为大端 uint32 微秒计数，`mcu_timestamp` 保留原值。约每 71 分 35 秒回绕，
0 也是合法计数，重复快照保持原时间。启动时驱动打印期望单位，并用主机单调时钟检查首段有效反馈。
若计数速率接近每秒 1000 次，会提示核对电控固件。驱动始终按微秒解析。
下行只规划小 yaw 和 pitch，上行保留大、小 yaw 实测量；详见
[哨兵协议，40/45 字节](../../../哨兵串口协议_电控对接.md)。

反馈帧偏移 34（`packet[34]`）用于姿态数据年龄扩展：最高位为
扩展标志，低 7 位为组包时刻相对 IMU 快照的毫秒年龄。`0x80`～`0xFE`
表示有效年龄 0～126 ms，`0xFF` 表示姿态无效或年龄超限，旧固件的 `0x00`
保持兼容。`mcu_timestamp` 已是 roll、pitch、yaw_small 及实际角速度共享的
IMU 快照采样时刻。有效姿态的 `serial/receive` 与两路 TF 共用校正后的时间戳，不再减去年龄。
姿态无效时只发布反馈和诊断，不发该帧 TF。

## qd::SerialDriverNode

串口驱动节点

### 发布话题

*  `serial/receive` (`rm_interfaces/msg/SerialReceiveData`) - 下位机发送到上位机的数据
*  `serial/pose_data_age_ms` (`std_msgs/msg/Float64`) - 组包时姿态快照的年龄，单位 ms；NaN 为旧协议，127 为无效
*  `tf` (`geometry_msgs/msg/TransformStamped`) - 云台的tf变换
  
### Subscribed Topics

* `armor_solver/cmd_gimbal` (`rm_interfaces/msg/GimbalCmd`) - 装甲板参考
* `rune_solver/cmd_gimbal` (`rm_interfaces/msg/GimbalCmd`) - 能量机关入口只发送无效参考

### 参数

* `target_frame` (string, default: "odom") - 下位机欧拉角的相对坐标系
* `timestamp_offset` (double, default: 0.0) - 反馈与两路 TF 共用的时间补偿，单位秒
* `max_timestamp_age` (double, default: 0.2) - 校正后的时间与 PC 接收时间偏差超过此秒数时，回退到 PC 接收时间并置 `pose_stamp_fallback`
* `port_name` (string, default: "/dev/ttyUSB0") - 串口设备对应的文件名
* `baud_rate` (int, default: 921600) - 哨兵视觉与电控的串口波特率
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

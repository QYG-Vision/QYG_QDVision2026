# QD26 视觉与电控串口通信协议（当前版）

更新日期：**2026-12-28**。本文对应当前工作区已修改的代码，可作为电控对接依据。
视觉主程序与手眼标定工具均使用本版反馈协议；电控固件须同步采用新帧头与帧尾。

## 链路与编码约定

| 项目 | 当前约定 |
| --- | --- |
| 波特率 | 921600 bit/s |
| 串口格式 | 8N1：8 数据位、无奇偶校验、1 停止位；无流控 |
| 传输形式 | 原始二进制字节流，文中的十六进制样例不是 ASCII 文本 |
| 帧长 | 两个方向均固定 24 字节，每帧表达一次完整指令或反馈 |
| 帧头 | 第 1 字节（偏移 0），固定 `0xA5` |
| 帧尾 | 第 24 字节（偏移 23），固定 `0x5A` |
| 字节序 | 所有多字节字段均为大端序，高字节在前 |
| 浮点格式 | IEEE 754 float32，直接表示物理值，不乘除 100 |
| 单位 | 角度 rad；角速度 rad/s；距离 m；弹速 m/s；姿态发布计数 µs（旧固件 ms） |
| 校验 | 当前无 CRC/BCC，预留校验字节发送时填 0 |
| 默认协议选项 | `infantry`；`hero`、`air`、`sentry` 采用相同的 24 字节布局 |
| 当前串口路径 | `/dev/serial/by-id/usb-1a86_USB_Serial-if00-port0` |

串口路径与波特率配置见 [serial_driver_params.yaml](../src/rm_bringup/config/node_params/serial_driver_params.yaml)。
以下字节编号从 **1** 开始，数组偏移从 **0** 开始。帧布局按字节紧凑排列，无结构体对齐填充。

## 视觉 → 电控：24 字节

| 字节 | 偏移 | 长度 | 字段 | 类型及含义 |
| --- | --- | --- | --- | --- |
| 1 | 0 | 1 | `header` | uint8，固定 `0xA5` |
| 2 | 1 | 1 | `fire_advice` | uint8，1 建议开火，0 不建议开火 |
| 3–6 | 2 | 4 | `yaw` | float32，云台目标绝对偏航角，rad，向左为正 |
| 7–10 | 6 | 4 | `pitch` | float32，云台目标绝对俯仰角，rad，向下为正 |
| 11–14 | 10 | 4 | `distance` | float32，目标距离，m；求解器通常以 −1 表示无目标 |
| 15 | 14 | 1 | `id` | uint8，目标编号 |
| 16–19 | 15 | 4 | `target_v_yaw` | float32，敌方目标自转角速度，rad/s |
| 20 | 19 | 1 | `target_state` | uint8，原始距离有限且大于 0 时为 1，否则为 0 |
| 21–22 | 20 | 2 | `reserved` | uint8[2]，保留，填 0 |
| 23 | 22 | 1 | `check_byte` | uint8，预留校验位，填 0，当前无 CRC/BCC |
| 24 | 23 | 1 | `tail` | uint8，固定 `0x5A` |

目标编号：0 未知，1～5 对应机器人编号，6 前哨站（`outpost`），7 哨兵（`sentry`），8 基地（`base`），9 `negative`；无法识别的编号字符串回退为 0。

`yaw/pitch` 是求解器输出的目标绝对角，可能包含角速度与额外预测时间产生的提前量。`target_v_yaw` 是敌方目标自转速度，不能作为本机云台角速度前馈。

当前协议没有发送云台参考角速度、角加速度、误差、`exp_yaw/exp_pitch`、命令时间戳或裁判系统数据；不能将 ROS 消息中的其他字段当作线路字段。

`target_state` 只表达距离条件，不保证其他字段合法。发送编码器对 NaN、Inf 或超出 float32 范围的浮点输入单独置 0；范围内的有限数值直接转换为 float32，不再按 int16 限幅。例如 `distance=0.001 m` 在线路上仍约为 `0.001`，状态为 1。

无目标时求解器通常输出不开火、距离 −1、角度和编号为 0。编码器保持原有各字段独立编码行为：不会仅因 `target_state=0` 自动清零其他字段、强制距离为 −1 或强制关闭开火建议。电控应结合目标状态与距离判定是否应用指令，不能把无目标的零角度当作回零命令；`fire_advice` 仅为开火建议。

## 电控 → 视觉：24 字节

| 字节 | 偏移 | 长度 | 字段 | 类型及含义 |
| --- | --- | --- | --- | --- |
| 1 | 0 | 1 | `header` | uint8，固定 `0xA5` |
| 2 | 1 | 1 | `mode` | uint8，视觉模式，合法值 0～5 |
| 3–6 | 2 | 4 | `roll` | float32，实际横滚角，rad，按约定坐标系右手旋转 |
| 7–10 | 6 | 4 | `pitch` | float32，实际俯仰角，rad，向下为正 |
| 11–14 | 10 | 4 | `yaw` | float32，实际偏航角，rad，向左为正 |
| 15–18 | 14 | 4 | `bullet_speed` | float32，电控提供的实际弹速，m/s |
| 19–22 | 18 | 4 | `mcu_timestamp` | uint32，同一次姿态解算完成后的 MCU 发布时间（µs） |
| 23 | 22 | 1 | `check_byte` | uint8，预留校验位，电控填 0，当前视觉不校验 |
| 24 | 23 | 1 | `tail` | uint8，固定 `0x5A` |

`mode` 含义：

| 值 | 视觉模式 |
| --- | --- |
| 0 | 识别红色装甲板 |
| 1 | 识别蓝色装甲板 |
| 2 | 识别红色小能量机关 |
| 3 | 识别蓝色小能量机关 |
| 4 | 识别红色大能量机关 |
| 5 | 识别蓝色大能量机关 |

模式 0 表示识别红色装甲板。`infantry` 同时订阅自瞄与能量机关指令，两者使用相同编码。

2026-12-24 根据电控侧提供的 Fight 模式说明，云台板本地 BMI088 的 roll、pitch、yaw 来自同一次解算。时间戳取姿态解算完成后的发布时刻，原始 IMU 采样和 USB 发送各有自己的时刻。yaw 不经过 CAN，三轴共用一次时间补偿。当前反馈不包含实际 yaw/pitch 角速度。

视觉收齐 24 字节、帧头尾正确、`mode∈[0,5]` 且四个浮点值均有限时，才更新 `/serial/receive`、模式与 TF。非法反馈不会提交部分字段；后续合法帧可直接恢复。负弹速等有限值不会被协议解码器拒绝，求解器仍按原有弹速有效性规则处理。

## 编解码与时序

- 所有串口角度使用 **rad**，目标自转角速度使用 **rad/s**，距离使用 **m**，弹速使用 **m/s**。上述物理量均为 float32；模式、编号、标志位保持 uint8，时间戳保持 uint32。
- float32 大端示例：`0.5 → 3F 00 00 00`，`−0.25 → BE 80 00 00`，`1.0 → 3F 80 00 00`。MCU 不应直接发送小端 float 结构体，应复制位模式后按高字节到低字节输出。
- 线路布局按字节紧凑排列，没有结构体对齐填充。部分 float 字段起始位置未按 4 字节对齐，电控应使用字节操作或 memcpy 编解码。
- 收发使用相同参考系与正方向，默认对应 `odom → gimbal_link`。TF 直接使用反馈弧度。线路编码器不额外对 yaw 归一化，电控不能依赖它自动限制到 ±π。
- 时间戳使用大端 uint32 微秒计数，原样保留在 `mcu_timestamp`。例如相邻姿态发布间隔为 1 ms 时，计数差为 1000。重复快照应保留原姿态发布计数。正常回绕周期为 4294.967296 秒，跨回绕按无符号差值计算。
- 反馈帧不含单位标志。微秒固件对应主工程 `wire_format: qd24-a5-5a-us`、标定 `Serial.mcu_timestamp_unit: us`。旧毫秒固件对应 `qd24-a5-5a` 和 `ms`。切换时同步更新两端配置并重启。
- 有效计数映射到主机时间后再加 `timestamp_offset`（秒）。计数为 0 时 ROS 使用接收时刻，不加偏移，不重置上一个非零锚点。标定端跳过该样本。
- 按 **24 字节定长**解析；载荷内出现 `0xA5` 或 `0x5A` 不作为分隔符，短读保留半帧。当前无 CRC/BCC，有限值与模式检查不能替代载荷校验。
- 帧头尾不匹配时逐字节滑动寻找下一处 `A5 … 5A`，候选帧的帧头和帧尾必须恰好相隔 23 字节。长度合法且帧头尾匹配后，再按上述反馈有效性条件校验载荷。
- 命令随话题回调发送，协议没有固定发送频率、序号、分片类型、确认、重传或分组超时。电控在收齐完整命令帧后应用指令，并按本地接收时间实现控制超时失效。
- `hero`、`air`、`sentry` 已同步采用相同的 24 字节布局；各自订阅话题及模式服务不同。哨兵底盘指令发送逻辑仍未启用。

### 完整帧样例

视觉下发 `fire_advice=1, yaw=0.5 rad, pitch=−0.25 rad, distance=1.25 m, id=3, target_v_yaw=0.125 rad/s, target_state=1`：

```text
A5 01 3F 00 00 00 BE 80 00 00 3F A0 00 00 03 3E 00 00 00 01 00 00 00 5A
```

电控反馈 `mode=1, roll=−0.125 rad, pitch=0.25 rad, yaw=1.0 rad, bullet_speed=16 m/s, mcu_timestamp=0x12345678`：

```text
A5 01 BE 00 00 00 3E 80 00 00 3F 80 00 00 41 80 00 00 12 34 56 78 00 5A
```

## 版本兼容与验证

2026-12-05 起，收发帧头由 `0xFF` 改为 `0xA5`，帧尾由 `0x0D` 改为 `0x5A`。
24 字节帧长、字段偏移、字节序和单位保持不变；旧帧头或旧帧尾均不再接受，电控固件与标定工具须同步更新。

本版使用一帧 24 字节表达完整指令或反馈，不包含分片类型、组序号或组装器；不兼容旧 `FF … 0D` 的 24 字节协议，也不兼容旧 16 字节协议。不进行自动协议识别，双方须统一使用本表。

回归测试覆盖完整 24 字节大端样例、非法反馈不修改输出及恢复、浮点异常值、模式与时间戳边界、短读与连续帧，以及旧帧头尾拒绝与恢复。
2026-12-05 已在 Docker 容器中编译串口驱动并通过其 15 个 gtest 用例；标定工具的 11 个协议用例与 7 个串口伪终端用例也已通过。
本次未连接真实电控验证；部署时须重新编译视觉串口驱动、标定工具和电控固件后联调。
标定工具的接收、姿态构造与流同步说明见 [QD_PROTOCOL.md](../QYG-open-cv-calibration/docs/QD_PROTOCOL.md)。

## 代码依据

- [float_protocol.hpp](../src/rm_hardware_driver/rm_serial_driver/include/rm_serial_driver/float_protocol.hpp)：24 字节布局、大端 float32 编解码及反馈校验。
- [protocol.hpp](../src/rm_hardware_driver/rm_serial_driver/include/rm_serial_driver/protocol.hpp)：目标编号与 ROS 数据接口。
- [infantry_protocol.cpp](../src/rm_hardware_driver/rm_serial_driver/src/protocol/infantry_protocol.cpp)：步兵实际收发与话题订阅。
- [fixed_packet_tool.hpp](../src/rm_hardware_driver/rm_serial_driver/include/rm_serial_driver/fixed_packet_tool.hpp)：定长帧提取与短读缓存。
- [serial_driver_node.cpp](../src/rm_hardware_driver/rm_serial_driver/src/serial_driver_node.cpp)：姿态发布时间映射和 TF。
- [serial_driver_params.yaml](../src/rm_bringup/config/node_params/serial_driver_params.yaml)：串口参数。
- [test_protocol_encoding.cpp](../src/rm_hardware_driver/rm_serial_driver/test/test_protocol_encoding.cpp)：完整帧字节与校验回归测试。

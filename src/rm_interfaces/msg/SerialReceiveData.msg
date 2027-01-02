std_msgs/Header header
uint8 mode
float32 bullet_speed
float32 roll # rad
float32 pitch # 单位 rad，与电控一致，向下为正
float32 yaw # rad
uint32 mcu_timestamp # MCU 原始姿态发布计数，默认 us，旧版 qd24-a5-5a 为 ms。对齐时间见 header.stamp
JudgeSystemData judge_system_data
# 上述姿态的度制副本，仅用于显示和调试。
float32 roll_deg
float32 pitch_deg
float32 yaw_deg

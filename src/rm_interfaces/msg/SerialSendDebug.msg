# 步兵自瞄指令的原始 header，stamp 为解算开始时间。
std_msgs/Header header
# 主机写入完整串口帧返回后的 ROS 时间，不代表 MCU 已收包。
builtin_interfaces/Time write_return_stamp
float64 predict_to_send_ms

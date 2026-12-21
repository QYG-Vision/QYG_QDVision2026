# 哨兵有效自瞄指令完整写入 PC 串口驱动后的统计。所有耗时单位为 ms。
std_msgs/Header header  # 写入成功时的 ROS 时间，尚未确认 MCU 收到
float64 image           # 图像时间戳到解算开始，预测时已计入
float64 solve           # 完整 solve() 耗时，已包含在 send 内
float64 send            # 解算开始到 PC 串口提交成功
float64 total           # 图像时间戳到 PC 串口提交成功，即 image + send

# 最近 1 秒内按指令等权统计均值和第 95 百分位数，总耗时按每条指令先求和再统计。
float64 send_avg
float64 send_p95
float64 total_avg
float64 total_p95
float64 config          # 规划参考时刻减解算开始时刻，供核对 predict2send_delay

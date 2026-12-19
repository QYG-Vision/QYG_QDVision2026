# 哨兵有效自瞄指令完整写入 PC 串口驱动后的统计。所有耗时单位为 ms。
std_msgs/Header header                     # 写入成功时的 ROS 时间，尚未确认 MCU 收到
float64 configured_delay_ms                # 本帧规划参考时刻减解算开始时刻，供核对 predict2send_delay
float64 image_age_ms                       # 图像时间戳到解算开始，预测时已计入
float64 solve_to_send_ms                    # 解算开始到 PC 串口提交成功
float64 image_to_send_ms                    # 上述两段之和
float64 solver_time_ms                      # 完整 solve() 耗时，已包含在 solve_to_send_ms

# 最近 1 秒内成功提交的有效指令按条等权统计。P95 表示第 95 百分位数。
# 先将每条指令的两段耗时相加，再计算总耗时的 P95。
uint32 sample_count                         # 最近 1 秒内成功提交并纳入统计的有效指令数
float64 image_age_mean_ms                   # 图像时间戳到解算开始的平均耗时
float64 image_age_p95_ms                    # 图像时间戳到解算开始的耗时 P95
float64 solve_to_send_mean_ms               # 解算开始到 PC 串口提交成功的平均耗时
float64 solve_to_send_p95_ms                # 解算开始到 PC 串口提交成功的耗时 P95
float64 image_to_send_mean_ms               # 图像时间戳到 PC 串口提交成功的平均总耗时
float64 image_to_send_p95_ms                # 图像时间戳到 PC 串口提交成功的总耗时 P95
float64 solver_time_mean_ms                 # 完整执行一次 solve() 的平均耗时
float64 solver_time_p95_ms                  # 完整执行一次 solve() 的耗时 P95

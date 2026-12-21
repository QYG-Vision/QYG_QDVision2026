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

# 单条指令的细分。缺失的时间段为 NaN，不参与其他段的计算。
uint64 frame            # 对应 VisionDelay.frame，同一帧可解算多次
float64 pc              # 检测流程入口到 PC 提交成功，全程单调时钟
float64 pc_avg          # 最近一秒有效 pc 的均值，按指令统计
float64 pc_p95          # 最近一秒有效 pc 的第 95 百分位数
float64 wait            # 目标缓存写入到本次解算开始，包含同帧复用时间
float64 mpc             # 两轴 tiny_solve 合计，已包含在 solve 中
float64 post            # 解算完成到发布指令前
float64 dispatch        # 发布指令前到串口发送函数入口
float64 serial          # 串口发送函数入口到 PC 提交成功，含编码和写入
float64 extra           # 人工额外外推配置，不计入任何实测时长
float64 residual        # send - config，正值表示本次提交晚于预估

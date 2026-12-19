# 最近 1 秒内有效匹配样本的均方根误差，按反馈样本等权统计。
std_msgs/Header header                 # 窗口内最新有效反馈的采样时间戳及参考坐标系
string target_id                       # 当前统计窗口对应的目标编号或类别
uint32 sample_count                    # 最近 1 秒内与规划成功匹配的有效反馈样本数
float64 span_ms                        # 窗口内最早与最新有效样本的时间差，单个样本时为 0，单位 ms
float64 yaw_rmse                       # yaw 跟踪误差（规划角减实测角）的均方根，单位 rad
float64 pitch_rmse                     # pitch 跟踪误差（规划角减实测角）的均方根，单位 rad
float64 yaw_velocity_rmse              # yaw 角速度跟踪误差（规划值减实测值）的均方根，单位 rad/s
float64 pitch_velocity_rmse            # pitch 角速度跟踪误差（规划值减实测值）的均方根，单位 rad/s
float64 yaw_plan_rmse                  # yaw 规划误差（参考角减规划角）的均方根，单位 rad
float64 pitch_plan_rmse                # pitch 规划误差（参考角减规划角）的均方根，单位 rad
float64 yaw_total_rmse                 # yaw 总误差（参考角减实测角）的均方根，单位 rad
float64 pitch_total_rmse               # pitch 总误差（参考角减实测角）的均方根，单位 rad

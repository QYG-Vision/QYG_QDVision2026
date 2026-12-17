# 最近 1 秒内有效匹配样本的均方根误差，按反馈样本等权统计。
std_msgs/Header header
string target_id
uint32 sample_count
float64 span_ms
float64 yaw_rmse                # 规划减实测，rad
float64 pitch_rmse
float64 yaw_velocity_rmse       # 规划减实测，rad/s
float64 pitch_velocity_rmse
float64 yaw_plan_rmse           # 参考减规划，rad
float64 pitch_plan_rmse
float64 yaw_total_rmse          # 参考减实测，rad
float64 pitch_total_rmse

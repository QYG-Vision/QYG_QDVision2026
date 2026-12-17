# 在反馈采样时刻插值。角度单位 rad，角速度单位 rad/s，误差均为有符号差。
std_msgs/Header header
string target_id
float64 plan_gap_ms             # 两个规划样本的间隔
float64 reference_yaw
float64 planned_yaw
float64 actual_yaw
float64 yaw_plan_error          # 参考减规划
float64 yaw_error               # 规划减实测
float64 yaw_total_error         # 参考减实测
float64 reference_pitch
float64 planned_pitch
float64 actual_pitch
float64 pitch_plan_error
float64 pitch_error
float64 pitch_total_error
float64 yaw_velocity_error      # 规划角速度减实测角速度
float64 pitch_velocity_error

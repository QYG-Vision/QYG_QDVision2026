# 在反馈采样时刻插值。角度单位 rad，角速度单位 rad/s，误差均为有符号差。
std_msgs/Header header                 # 用于对齐规划轨迹的电控反馈采样时间戳及参考坐标系
string target_id                       # 与本次反馈匹配的规划目标编号或类别
float64 plan_gap_ms                    # 插值所用两个规划样本的时间间隔，直接命中同一点时为 0，单位 ms
float64 reference_yaw                  # 对齐到反馈采样时刻的 yaw 参考角，单位 rad
float64 planned_yaw                    # 对齐到反馈采样时刻的 yaw 规划角，单位 rad
float64 actual_yaw                     # 电控实测 yaw 角，双 yaw 模式下取小 yaw，单位 rad
float64 yaw_plan_error                 # yaw 规划误差，参考角减规划角，取最短角差，单位 rad
float64 yaw_error                      # yaw 跟踪误差，规划角减实测角，取最短角差，单位 rad
float64 yaw_total_error                # yaw 总误差，参考角减实测角，取最短角差，单位 rad
float64 reference_pitch                # 对齐到反馈采样时刻的 pitch 参考角，向下为正，单位 rad
float64 planned_pitch                  # 对齐到反馈采样时刻的 pitch 规划角，向下为正，单位 rad
float64 actual_pitch                   # 电控实测 pitch 角，向下为正，单位 rad
float64 pitch_plan_error               # pitch 规划误差，参考角减规划角，单位 rad
float64 pitch_error                    # pitch 跟踪误差，规划角减实测角，单位 rad
float64 pitch_total_error              # pitch 总误差，参考角减实测角，单位 rad
float64 yaw_velocity_error             # 反馈采样时刻的 yaw 规划角速度减实测角速度，单位 rad/s
float64 pitch_velocity_error           # 反馈采样时刻的 pitch 规划角速度减实测角速度，单位 rad/s

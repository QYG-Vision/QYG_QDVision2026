# 同一反馈采样时刻的跟踪曲线，所有角度和误差均为度。
std_msgs/Header header   # 电控姿态采样时间和参考坐标系
TrackingAxis yaw         # 角差取最短弧
TrackingAxis pitch       # 向下为正

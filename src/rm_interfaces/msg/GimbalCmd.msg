# 控制链路角度仍为 rad，角速度仍为 rad/s。*_deg 字段仅用于可视化和调试。
std_msgs/Header header
string id # 1 2 3 4 5 outpost sentry base negative
float64 yaw         # 发送给云台要达到的 yaw 角度，含超调量，rad
float64 pitch       # 发送给云台要达到的 pitch 角度，含超调量，向下为正，rad
float64 exp_yaw     # 实际期望到达的 yaw 角度，rad
float64 exp_pitch   # 实际期望到达的 pitch 角度，向下为正，rad
float64 yaw_diff    # 云台当前 yaw 与期望 yaw 的差值，rad
float64 pitch_diff  # 期望 pitch 与当前 pitch 的差值，向下为正，rad
float64 distance    # 目标距离，m
bool fire_advice    # 是否建议开火
float64 bullet_speed    # 解算使用的弹速，单位 m/s；首次有效反馈前为 0
float64 yaw_vel     # 几何瞄准 yaw 角速度，rad/s
float64 pitch_vel   # 几何瞄准 pitch 角速度，rad/s，向下为正
float64 target_v_yaw # EKF 状态量 v_yaw，目标自转角速度，rad/s
# 下面字段是对应角度的度制副本，不参与串口控制。
float64 yaw_deg
float64 pitch_deg
float64 exp_yaw_deg
float64 exp_pitch_deg
float64 yaw_diff_deg
float64 pitch_diff_deg
float64 yaw_vel_deg_s
float64 pitch_vel_deg_s
float64 target_v_yaw_deg_s

# 规划窗口中点，角度和误差单位 rad。无效时角度与误差为 NaN。
std_msgs/Header header                 # 本轮规划生成时间戳及目标坐标系，未跟踪时使用当前时间
builtin_interfaces/Time plan_stamp     # 有效规划对应的云台指令时间戳，参考无效时为零值
string target_id                       # 本轮规划对应的目标编号或类别
bool reference_valid                   # 本轮 yaw 与 pitch 的完整规划参考是否有效
string status                          # 本轮规划状态，valid 表示有效，其他值说明无效原因
int32 selected_armor_index -1          # 窗口中点选中的装甲板下标，未选中时为 -1
float64 reference_yaw                  # 窗口中点的期望 yaw 角，对应 exp_yaw，单位 rad
float64 reference_pitch                # 窗口中点的期望 pitch 角，对应 exp_pitch，向下为正，单位 rad
float64 planned_yaw                    # 窗口中点输出给云台的规划 yaw 角，单位 rad
float64 planned_pitch                  # 窗口中点输出给云台的规划 pitch 角，向下为正，单位 rad
float64 yaw_plan_error                 # yaw 参考角减规划角，取最短角差，单位 rad
float64 pitch_plan_error               # pitch 参考角减规划角，单位 rad
float64 solve_time_ms                  # 本轮 yaw 与 pitch 两轴求解器耗时之和，单位 ms

# 规划窗口中点，角度和误差单位 rad。无效时角度与误差为 NaN。
std_msgs/Header header          # 规划生成时刻
builtin_interfaces/Time plan_stamp  # 输出参考时刻
string target_id
bool reference_valid
string status
int32 selected_armor_index -1
float64 reference_yaw
float64 reference_pitch
float64 planned_yaw
float64 planned_pitch
float64 yaw_plan_error          # 参考减规划，按最短角差
float64 pitch_plan_error
float64 solve_time_ms           # 两轴求解器耗时之和

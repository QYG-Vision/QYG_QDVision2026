# 与同次 cmd_gimbal 共用解算开始时间，image_stamp 是图像时间。
std_msgs/Header header
builtin_interfaces/Time image_stamp
# 旋转等级和解算分支。aim_mode 取值与 TrackingDebug 一致。
int32 top_level
uint8 aim_mode
# 单板预测点至同编号最近观测点，单位 m。无匹配为 -1。
float64 match_distance_m
# 期望指向相对云台反馈的有符号差值，左正、下正，单位度。
float64 yaw_diff_deg
float64 pitch_diff_deg
# 配置的完整宽高，单位 mm。max_out_error 为无量纲比例。
float64 shooting_range_width_mm
float64 shooting_range_height_mm
float64 max_out_error
# 当前指向误差的绝对值和考虑倾角后的单侧限值，单位 mm。
# 只描述云台指向这一项，不代表所有判据均已通过。
float64 yaw_error_mm
float64 pitch_error_mm
float64 yaw_limit_mm
float64 pitch_limit_mm
# 配置值与本次解算耗时分开显示，单位 ms。
float64 configured_predict2send_ms
float64 image_to_predict_ms
float64 solve_ms

# 全局瞄准误差统计。合格率按有效反馈样本等权计算，可用于拨弹调速，不代表实弹命中率。
std_msgs/Header header           # 有效样本为反馈采样时间及参考坐标系，无效状态为发布时刻
string target_id                 # 当前参考对应的车辆编号或类别
int32 selected_armor_index -1    # 反馈时刻选中的车体装甲板下标，未知为 -1
string status                    # no_reference / waiting_feedback / warming_up / ready / feedback_timeout
bool sample_valid                # 是否有新的有效对齐样本，无效状态不计入统计
bool window_ready                # 连续采样已满一个统计窗口，且窗口内至少有两个有效样本

float64 distance_m               # 反馈时刻插值的预测装甲板空间距离，单位 m
float64 yaw_total_error          # 参考 yaw 减实测 yaw 的最短有符号角差，单位 rad
float64 pitch_total_error        # 参考 pitch 减实测 pitch 的有符号角差，向下为正，单位 rad
float64 yaw_threshold_rad        # 由全局水平单边容差和本次距离换算的 yaw 角度上限，单位 rad
float64 pitch_threshold_rad      # 由全局垂直单边容差和本次距离换算的 pitch 角度上限，单位 rad
bool yaw_pass                    # yaw 误差绝对值不超过本次 yaw 上限
bool pitch_pass                  # pitch 误差绝对值不超过本次 pitch 上限
bool sample_pass                 # 本次两轴同时合格，无效样本须先看 sample_valid

float64 statistics_window_ms     # 当前统计窗口长度，单位 ms
float64 span_ms                  # 窗口内最早和最新有效样本的时间差，单位 ms
uint32 sample_count              # 窗口内有效样本总数
uint32 pass_count                # 窗口内两轴同时合格的样本数
float64 pass_ratio               # 合格数除以有效样本数，范围 0～1，预热时为暂算值，无样本为 NaN

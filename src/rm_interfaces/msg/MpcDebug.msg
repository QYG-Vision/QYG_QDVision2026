# header 是本轮规划时刻，target_header 是输入 EKF 状态的图像时刻。
std_msgs/Header header                 # 当前 MPC 规划生成时刻及目标状态所在坐标系
std_msgs/Header target_header          # 输入 EKF 目标状态对应的原始图像时刻及坐标系
bool tracking                          # 规划时跟踪器是否处于有效跟踪状态
string target_id                       # 规划对象的目标编号/类别
float64 target_yaw                     # EKF 输入的目标当前 yaw 状态，单位 rad
float64 target_v_yaw                   # EKF 输入的目标自转角速度，单位 rad/s
bool reference_valid                   # yaw 与 pitch 的完整 MPC 参考轨迹是否有效并被采用
string status                          # 本轮整体规划状态：valid 或无效原因
float64 dt                             # MPC 相邻采样点之间的时间间隔，单位 s
int32 output_index                     # 从规划序列中取作当前输出的采样点下标
# 编号对应输入 Target 的半径/高度数组下标，不是识别数字或当前可见板编号。
int32 selected_armor_index -1          # 窗口中点选中的装甲板下标；无有效目标时为 -1
float64 reference_yaw                  # 选中装甲板在窗口中点的 yaw 参考角，单位 rad
float64 reference_pitch                # 选中装甲板在窗口中点的 pitch 参考角，单位 rad
# 时间相对命中预测状态，窗口中点为 0；编号在求解无效时仍保留。
float64[] time_offsets                 # 各预测采样点相对命中预测时刻的偏移，窗口中点为 0，单位 s
int32[] armor_indices                  # 各预测采样点选用的装甲板下标，与 time_offsets 一一对应
float64[] yaw_reference                # 各预测采样点的 yaw 角参考轨迹，单位 rad，与 time_offsets 对齐
float64[] pitch_reference              # 各预测采样点的 pitch 角参考轨迹，单位 rad，与 time_offsets 对齐
MpcAxisDebug yaw                       # yaw 单轴 MPC 的输出轨迹、收敛状态和约束残差
MpcAxisDebug pitch                     # pitch 单轴 MPC 的输出轨迹、收敛状态和约束残差

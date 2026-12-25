# 图像观测时间，坐标系与 /armor_solver/target 一致
std_msgs/Header header
string id
# 0 LOST, 1 DETECTING, 2 TRACKING, 3 TEMP_LOST
uint8 tracker_state
int32 top_level
# 本图像用于生成云台命令的分支。未解算或无有效结果时为 0。
uint8 NO_SOLUTION=0
uint8 POINT_MODEL=1
uint8 DIRECT=2
uint8 WAITING=3
uint8 aim_mode
# 同一帧可以有多个事件，按位组合
uint8 NORMAL=0
uint8 ARMOR_SWITCH=1
uint8 TARGET_CHANGE=2
uint8 MODEL_CHANGE=4
uint8 TEMP_LOST=8
uint8 RESET=16
uint8 DISTANCE_RESET=32
uint8 INVALID_STATE=64
uint8 events
# 单板 EKF 更新前的预测和更新后的状态，位置 m，速度 m/s
bool has_prediction
geometry_msgs/Point predicted_position
geometry_msgs/Vector3 predicted_velocity
geometry_msgs/Point position
geometry_msgs/Vector3 velocity
# 同编号最近板到预测位置的距离，无匹配时为 -1
float64 match_distance
# 单板 EKF 当前估计的协方差，行优先，顺序 x vx y vy z vz
float64[36] covariance

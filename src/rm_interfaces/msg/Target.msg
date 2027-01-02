std_msgs/Header header
bool tracking
string id
int32 armors_num
geometry_msgs/Point position
geometry_msgs/Vector3 velocity
geometry_msgs/Point position_armor
geometry_msgs/Vector3 velocity_armor
float64 yaw # rad
float64 v_yaw # rad/s
int32 top_level
float64[] dz_list
float64[] radius_list
float64 nis
# 目标朝向和自转速度的度制副本，仅用于显示和调试。
float64 yaw_deg
float64 v_yaw_deg_s

std_msgs/Header header

# 当前图像帧内检测到的同号装甲板数量，以及真正进入整车 EKF 的更新次数
int32 frame_board_count
int32 accepted_update_count

# 当前帧内本次更新的序号、同号装甲板序号和匹配到的整车板位
int32 update_index
int32 armor_index
int32 best_offset

# 本次更新前的整车状态
float64 prior_xc
float64 prior_yc
float64 prior_vxc
float64 prior_vyc
float64 prior_yaw
float64 prior_v_yaw
float64 prior_r
float64 prior_dr

# 当前装甲板在目标坐标系下的空间观测和自身 yaw
float64 measurement_armor_x
float64 measurement_armor_y
float64 measurement_armor_z
float64 measurement_yaw                      # 兼容字段，与优化后的 yaw 相同
float64 raw_pnp_yaw                          # 进入 SolveYawPnP 前、已变换到目标坐标系的 yaw
float64 single_or_double_optimized_yaw       # SingleArmor/DoubleArmor 优化后送入 EKF 的 yaw

# 更新前状态经当前板位观测模型得到的预测装甲板状态
float64 predicted_armor_x
float64 predicted_armor_y
float64 predicted_armor_z
float64 predicted_armor_yaw

# 球坐标观测残差；两个 yaw 残差均已归一化到 [-pi, pi]
float64 innovation_position_yaw
float64 innovation_pitch
float64 innovation_distance
float64 innovation_armor_yaw

# 本次观测在最终板位下的匹配距离，以及更新后的新息平方统计量
float64 mahalanobis
float64 nis

# 本次更新后的整车状态
float64 posterior_xc
float64 posterior_yc
float64 posterior_vxc
float64 posterior_vyc
float64 posterior_yaw
float64 posterior_v_yaw
float64 posterior_r
float64 posterior_dr

std_msgs/Header header                       # 当前图像帧的时间戳及装甲板观测所在的目标坐标系

# 当前图像帧内检测到的同号装甲板数量，以及真正进入整车 EKF 的更新次数
int32 frame_board_count                      # 本帧与跟踪目标同号的装甲板总数，含未通过匹配的观测
int32 accepted_update_count                  # 本帧整车 EKF 实际接受的观测更新总次数

# 当前帧内本次更新的序号、同号装甲板序号和匹配到的整车板位
int32 update_index                           # 本次更新在本帧已接受更新中的序号，从 0 开始
int32 armor_index                            # 当前观测在本帧同号装甲板中的序号，从 0 开始
int32 best_offset                            # 匹配到的整车板位下标，从 0 开始，按板间角依次递增

# 本次更新前的整车状态
float64 prior_xc                             # 本次更新前整车旋转中心的 x 坐标，单位 m
float64 prior_yc                             # 本次更新前整车旋转中心的 y 坐标，单位 m
float64 prior_vxc                            # 本次更新前整车旋转中心沿 x 轴的速度，单位 m/s
float64 prior_vyc                            # 本次更新前整车旋转中心沿 y 轴的速度，单位 m/s
float64 prior_yaw                            # 本次更新前整车模型中 0 号板位的 yaw 角，单位 rad
float64 prior_v_yaw                          # 本次更新前目标自转角速度，单位 rad/s
float64 prior_r                              # 本次更新前整车基准半径 r，单位 m
float64 prior_dr                             # 本次更新前四板模型的半径差 dr（1、3 号板半径为 r + dr），单位 m

# 当前装甲板在目标坐标系下的空间观测和自身 yaw
float64 measurement_armor_x                  # 当前装甲板在目标坐标系中的实测 x 坐标，单位 m
float64 measurement_armor_y                  # 当前装甲板在目标坐标系中的实测 y 坐标，单位 m
float64 measurement_armor_z                  # 当前装甲板在目标坐标系中的实测 z 坐标，单位 m
float64 measurement_yaw                      # 送入 EKF 的装甲板 yaw 角，与优化后字段相同，单位 rad
float64 raw_pnp_yaw                          # 转换到目标坐标系后、进入 SolveYawPnP 前的 PnP yaw 角，单位 rad
float64 single_or_double_optimized_yaw       # 经 SingleArmor 或 DoubleArmor 优化后送入 EKF 的 yaw 角，单位 rad

# 更新前状态经当前板位观测模型得到的预测装甲板状态
float64 predicted_armor_x                    # 匹配板位在目标坐标系中的预测 x 坐标，单位 m
float64 predicted_armor_y                    # 匹配板位在目标坐标系中的预测 y 坐标，单位 m
float64 predicted_armor_z                    # 匹配板位在目标坐标系中的预测 z 坐标，单位 m
float64 predicted_armor_yaw                  # 匹配板位自身的预测 yaw 角，单位 rad

# 球坐标观测残差；两个 yaw 残差均已归一化到 [-pi, pi]
float64 innovation_position_yaw              # 装甲板位置方位角的观测值减预测值，取最短角差，单位 rad
float64 innovation_pitch                     # 装甲板位置俯仰角的观测值减预测值，单位 rad
float64 innovation_distance                  # 装甲板空间距离的观测值减预测值，单位 m
float64 innovation_armor_yaw                 # 装甲板自身 yaw 角的观测值减预测值，取最短角差，单位 rad

# 本次观测在最终板位下的匹配距离，以及更新后的新息平方统计量
float64 mahalanobis                          # 匹配板位的马氏距离平方，无量纲，在通过筛选的板位中取最小值
float64 nis                                  # 本次 EKF 更新的归一化新息平方（NIS），无量纲

# 本次更新后的整车状态
float64 posterior_xc                         # 本次更新后整车旋转中心的 x 坐标，单位 m
float64 posterior_yc                         # 本次更新后整车旋转中心的 y 坐标，单位 m
float64 posterior_vxc                        # 本次更新后整车旋转中心沿 x 轴的速度，单位 m/s
float64 posterior_vyc                        # 本次更新后整车旋转中心沿 y 轴的速度，单位 m/s
float64 posterior_yaw                        # 本次更新后整车模型中 0 号板位的 yaw 角，单位 rad
float64 posterior_v_yaw                      # 本次更新后目标自转角速度，单位 rad/s
float64 posterior_r                          # 本次更新后整车基准半径 r，单位 m
float64 posterior_dr                         # 本次更新后四板模型的半径差 dr（1、3 号板半径为 r + dr），单位 m

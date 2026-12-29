# 所有角度使用 rad，角速度使用 rad/s，角加速度使用 rad/s²。
std_msgs/Header header                 # 有效 MPC 指令的规划参考时刻及坐标系，不能用作解算开始时间
string id                              # 当前目标编号：1～5、outpost、sentry、base 或 negative
float64 yaw                            # 发送给云台的最终 yaw 目标角，包含超调/预测补偿
float64 pitch                          # 发送给云台的最终 pitch 目标角，包含超调/弹道补偿，向下为正
float64 exp_yaw                        # 独立评价 yaw，保留飞行时间，不含额外前移
float64 exp_pitch                      # 独立评价 pitch，同上，向下为正
float64 yaw_diff                       # 当前 yaw 与期望 yaw 的角度误差
float64 pitch_diff                     # 期望 pitch 与当前 pitch 的角度误差，向下为正
float64 distance                       # 云台到预测瞄准点的空间距离，单位 m
uint8 feed_rate_hz 0                   # 拨弹速度，0～20 发/s，独立于开火建议
bool fire_advice                       # 当前角度误差和弹速等条件是否满足建议开火要求
float64 bullet_speed                   # 解算实际采用的电控弹速，单位 m/s；未收到有效值时为 0
float64 yaw_vel                        # 几何瞄准角的 yaw 角速度，单位 rad/s
float64 pitch_vel                      # 几何瞄准角的 pitch 角速度，单位 rad/s，向下为正
float64 target_v_yaw                   # EKF 估计的目标自身旋转角速度，单位 rad/s

# V2 完整规划参考；完整规划参考有效时为 true。
bool reference_valid                   # 下列完整规划速度、加速度参考是否有效
float32 yaw_vel_rad_s                  # 最终 yaw 轨迹在规划时刻的角速度，单位 rad/s
float32 pitch_vel_rad_s                # 最终 pitch 轨迹在规划时刻的角速度，单位 rad/s，向下为正，含弹道补偿
float32 yaw_acc_rad_s2                 # 最终 yaw 轨迹在规划时刻的角加速度，单位 rad/s²
float32 pitch_acc_rad_s2               # 最终 pitch 轨迹在规划时刻的角加速度，单位 rad/s²，向下为正

string reference_status                # MPC 参考状态：valid 或无效原因；仅用于 ROS 调试，不占串口字节

# 以下计时仅随本机 ROS 消息传递，不写入电控协议。未计时的指令保持零值。
builtin_interfaces/Time image_stamp        # 目标对应的图像时间（ROS 时钟）
builtin_interfaces/Time solve_start_stamp  # 本次解算起点（ROS 时钟），与图像和规划时刻比较
int64 solve_start_steady_ns                # 同一台 PC 的单调时钟读数，供串口节点计算耗时
int64 solver_time_ns                       # solver->solve() 完整耗时，属于解算到发送的一部分
uint64 vision_frame                        # 本次使用的共享帧序号，0 表示无帧计时
int64 vision_start_steady_ns               # 该帧进入公共检测流程的单调时刻，ns
int64 target_ready_steady_ns               # 该帧写入目标缓存的单调时刻，ns
int64 publish_steady_ns                    # 发布本条指令前的单调时刻，ns
float64 mpc_ms                             # 两轴 tiny_solve 合计耗时，包含在 solver_time_ns 中
float64 extra_ms                           # 本次人工额外外推配置，ms，非实测耗时

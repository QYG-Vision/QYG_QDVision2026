std_msgs/Header header                     # 电控反馈对应的同步后时间戳及云台参考坐标系
uint8 mode                                 # 电控指定的视觉工作模式码，如自瞄颜色或大小符模式
float32 bullet_speed                       # 电控反馈的当前弹速，单位 m/s
float32 roll                               # 云台当前 roll 姿态角，单位 rad
float32 pitch                              # 云台当前 pitch 姿态角，单位 rad，与电控一致，向下为正
float32 yaw                                # 供现有相机 TF 使用的小 yaw 姿态角，单位 rad；双 yaw 未启用时为唯一 yaw
uint32 mcu_timestamp                       # 哨兵 IMU 采样时刻的原始微秒计数，按 2^32 回绕，0 有效
JudgeSystemData judge_system_data          # 电控转发的裁判系统与操作手指令数据

float32 yaw_actual_vel_rad_s               # 本帧小 yaw 实际姿态角速度，单位 rad/s
float32 pitch_actual_vel_rad_s             # 本帧 pitch 实际姿态角速度，单位 rad/s，向下为正

# 哨兵两路实测绝对 yaw，rad；yaw 别名为小 yaw，供现有相机 TF 使用。
bool dual_yaw_feedback                     # 是否收到哨兵协议的双 yaw 实测反馈；false 时 yaw_large/yaw_small 无效
float32 yaw_large                          # 大 yaw 轴的实际绝对姿态角，单位 rad
float32 yaw_small                          # 小 yaw 轴的实际绝对姿态角，单位 rad；与 yaw 字段保持一致

bool pose_valid true       # 可用于时间对齐的新姿态，兼容虚拟反馈
bool pose_age_supported                    # 本帧包含 IMU 姿态年龄扩展
uint16 pose_age_ms                         # 组包时姿态年龄，仅支持且有效时可用，不重复扣减时间戳
bool pose_stamp_fallback                  # 同步异常时使用 PC 接收时间，不能用于对齐统计

# 与 TimeSynchronizer::Status 对应。重复、乱序仅更新非姿态信息，重置即新时间段。
uint8 POSE_NORMAL=0
uint8 POSE_DUPLICATE=1
uint8 POSE_OUT_OF_ORDER=2
uint8 POSE_RESET=3
uint8 POSE_STALE=4
uint8 POSE_INVALID=5
uint8 pose_sync_status

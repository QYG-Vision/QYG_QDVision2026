# /armor_solver/debug 每次指令决策的快照。无效浮点量为 NaN，角度均为度。
std_msgs/Header header   # 决策时间与目标坐标系，不是云台采样时刻
string id                # 当前目标编号或类别
bool tracking            # 已跟踪到目标
int32 plate -1           # 选中的整车板位，未知为 -1
float64 distance         # 本轮规划目标三维距离，m

# 只使用当前连续选板区间内最近的有效对齐反馈。正负方向与跟踪误差一致。
float64 yaw_err          # 参考减实测，取最短角差
float64 pitch_err        # 参考减实测，向下为正
float64 yaw_tolerance    # 同采样时刻水平容差，度
float64 pitch_tolerance  # 同采样时刻竖直容差，度
float64 tolerance_ratio  # 两轴绝对误差与容差比值的较大者
float64 sample_age_ms    # 对齐样本从 IMU 采样到决策的年龄，ms

# 本次请求使用的未来板姿态，与上方 IMU 对齐的评价时刻分开。
float64 future_facing    # 同板预测到达面对角，度，取绝对值后按投影面积调速
uint8 feed               # 实际请求，整数发/s。许可撤销时为 0，许可通过也可为 0

float64 heat             # 裁判反馈热量
float64 heat_max         # 裁判热量上限
float64 heat_boundary    # 允许下一发的当前热量上界，已扣除预留
float64 heat_age_ms      # 裁判数据年龄，含本机接收后经过的时间，ms
int8 heat_state -1       # -1 未监测，0 未初始化，1 正常，2 余量不足，3 过热，4 过期，5 无效，6 离线

bool tolerance_fire      # 实时对齐和双轴容差通过，尚未检查热量和拨弹配置
bool heat_fire           # 热量侧允许开火，旁路时为 true
bool fire                # 最终开火建议
string reason            # 首个未通过的判定，放行时为 normal

float64 bullet_speed     # 本轮采用的弹速，m/s
float64 ballistic        # 中点弹道补偿增量，向上为正
float64 offset           # 中点手动 pitch 补偿，向上为正

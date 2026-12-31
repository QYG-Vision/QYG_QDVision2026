# 每次指令决策的快照。无效浮点量为 NaN，角度均为度。
std_msgs/Header header   # 决策时间与目标坐标系，不是云台采样时刻
string id                # 当前目标编号或类别
bool tracking            # 已跟踪到目标
int32 plate -1           # 选中的整车板位，未知为 -1
float64 distance         # 对齐样本的三维距离，尚无样本时取本轮预测距离，m

# 只使用当前连续选板区间内最近的有效对齐反馈。正负方向与跟踪误差一致。
float64 yaw_err          # 参考减实测，取最短角差
float64 pitch_err        # 参考减实测，向下为正
float64 yaw_mean         # 统计窗口内水平误差的有符号均值
float64 pitch_mean       # 统计窗口内垂直误差的有符号均值
float64 yaw_mm           # 水平等效偏差，mm，非实弹落点
float64 pitch_mm         # 垂直等效偏差，mm
float64 rms              # 统计窗口双轴合成 RMS，度
float64 bias             # 双轴均值向量的模，度
float64 jitter           # 去均值后的双轴合成 RMS，度
float64 rms_span_ms      # 当前板统计已覆盖的时间，ms
float64 rms_full         # 全速区上界，度
float64 rms_min          # 最低速区下界，度
float64 rms_limit        # 误差放行上限，度，0 仅统计
float64 feed_target      # 平方映射的浮点目标，未取整，发/s
uint8 feed_req           # 误差侧整数请求，统计窗口未满时至多为最低速度，发/s
uint8 feed               # 最终下发速度，停火时为 0，发/s

float64 heat             # 裁判反馈热量
float64 heat_max         # 裁判热量上限
float64 heat_boundary    # 允许下一发的当前热量上界，已扣除预留
float64 heat_age_ms      # 裁判数据年龄，含本机接收后经过的时间，ms
int8 heat_state -1       # -1 未监测，0 未初始化，1 正常，2 余量不足，3 过热，4 过期，5 无效，6 离线

bool mpc_fire            # 规划器给出的开火建议
bool rms_fire            # 当前板 RMS 允许开火
bool heat_fire           # 热量侧允许开火，旁路时为 true
bool fire                # 最终开火建议
string reason            # 首个未通过的判定，放行时为 normal

float64 bullet_speed     # 本轮采用的弹速，m/s
float64 ballistic        # 中点弹道补偿增量，向上为正
float64 offset           # 中点手动 pitch 补偿，向上为正

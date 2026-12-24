# 每次指令决策的快照。无效浮点量为 NaN，角度均为度。
std_msgs/Header header   # 决策时间与目标坐标系，不是云台采样时刻
string id                # 当前目标编号或类别
bool tracking            # 已跟踪到目标
int32 plate -1           # 选中的整车板位，未知为 -1
float64 distance         # 对齐样本的三维距离，尚无样本时取本轮预测距离，m

# 只使用当前连续选板区间内最近的有效对齐反馈。正负方向与跟踪误差一致。
float64 yaw_err          # 参考减实测，取最短角差
float64 pitch_err        # 参考减实测，向下为正
float64 yaw_limit        # 水平单边角度容差
float64 pitch_limit      # 垂直单边角度容差
float64 yaw_mm           # 水平等效偏差，mm，非实弹落点
float64 pitch_mm         # 垂直等效偏差，mm
float64 accuracy         # 满窗后两轴同时合格的样本占比，0～100%

bool mpc_fire           # 误差判定前的规划开火建议
bool fire               # 最终开火建议
string reason           # 未放行的首要原因，放行时为 normal

float64 bullet_speed     # 本轮采用的弹速，m/s
float64 ballistic        # 中点弹道补偿增量，向上为正
float64 offset           # 中点手动 pitch 补偿，向上为正

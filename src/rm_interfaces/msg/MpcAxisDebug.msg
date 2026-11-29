# 单轴求解诊断；attempted=false 时数值无效，accepted 与 converged 含义独立。
bool attempted                         # 本轴本轮是否实际调用了 MPC 求解器；false 时后续数值均无效
bool accepted                          # 本轴求解结果是否通过业务侧约束检查并被接受
bool converged                         # TinyMPC 的 ADMM 迭代是否按收敛条件结束
string status                          # 本轴诊断状态，例如 valid、acceleration_limit 或求解失败原因
int32 iterations                       # 本轴 TinyMPC 实际执行的 ADMM 迭代次数
float64 solve_time_ms                  # 本轴 MPC 求解耗时，单位 ms
float64 max_acceleration               # 当前配置允许的最大角加速度，单位 rad/s²
float64 acceleration_tolerance         # 角加速度限幅判定容差，单位 rad/s²
float64 position                       # 规划窗口中点的输出角度，单位 rad
float64 velocity                       # 规划窗口中点的输出角速度，单位 rad/s
float64 acceleration                   # 规划窗口中点的输出角加速度，单位 rad/s²
float64 acceleration_excess            # 输出角加速度超出上限的量；未超限为 0，单位 rad/s²
float64 primal_residual_state          # ADMM 状态变量的原始残差最大值，无量纲诊断量
float64 primal_residual_input          # ADMM 输入变量的原始残差最大值，无量纲诊断量
float64 dual_residual_state            # ADMM 状态变量的对偶残差最大值，无量纲诊断量
float64 dual_residual_input            # ADMM 输入变量的对偶残差最大值，无量纲诊断量
# 与参考采样点对齐；角度 rad，角速度 rad/s，角加速度 rad/s²（少一个末端点）。
float64[] positions                    # 每个规划采样点的角度轨迹，单位 rad，与参考时间点对齐
float64[] velocities                   # 每个规划采样点的角速度轨迹，单位 rad/s，与 positions 对齐
float64[] accelerations                # 相邻采样点间的角加速度轨迹，单位 rad/s²；比 positions 少一个末端点

# 热量控制与监测，未知浮点值为 NaN，所有速度均为指令值
std_msgs/Header header                 # 热量监测消息的发布时间戳
uint8 UNINITIALIZED=0                  # 尚未收到热量反馈
uint8 NORMAL=1                         # 反馈有效且热量占比低于预警阈值
uint8 WARNING=2                        # 热量占比达到预警阈值，当前热量尚未超过上限
uint8 OVERHEAT=3                       # 当前热量严格大于热量上限
uint8 STALE=4                          # 在线热量数据过期或电控反馈断流
uint8 INVALID=5                        # 反馈被标记无效、热量上限为 0 或反馈年龄未知
uint8 OFFLINE=6                        # 电控持续明确上报裁判链路离线，放行误差调速
uint8 status                           # 当前热量监测状态，对应上方状态常量
string reason                          # 当前状态的原因标识，如 timeout、zero_limit 或 over_limit
bool feedback_valid                    # 热量反馈是否在线、有效且未超时
bool referee_online                    # 最近一帧反馈中的裁判系统链路是否在线
float64 current_heat                   # 裁判系统反馈的当前枪口热量
float64 heat_limit                     # 裁判系统给出的枪口热量上限
float64 cooling_value                  # 枪口每秒冷却值，单位热量/s
float64 heat_ratio                     # 当前热量除以热量上限，无量纲，超过 1 表示超限
float64 remaining_heat                 # 热量上限减当前热量，超限时为负值
float64 feedback_age_ms                # 电控上报的热量年龄加上接收后已过时间，单位 ms
float64 feedback_interval_ms           # 根据反馈年龄还原的相邻裁判热量样本时间差，单位 ms
# 上一个裁判样本仅按冷却外推到当前样本，残差包含新增热量
float64 estimated_heat                 # 上次热量按 100 ms 冷却周期外推到本次采样的估计值，不计新增热量
float64 model_error                    # 当前实测热量减估计热量，包含期间新增的热量
bool model_warning                     # 热量残差绝对值是否达到模型告警阈值
bool overheat                          # 当前状态是否为 OVERHEAT，热量等于上限时为 false
bool command_present                   # 自上次重置指令统计以来是否已记录过指令
bool protection_required               # 当前热量限速为 0，需要撤销开火建议，旁路时只提示
bool constraint_violation              # 建议开火时是否违反许可、超过输入速度或超出 1～20 发/s 范围
float64 input_speed                    # 输入拨弹速度，未获开火许可时记为 0，单位发/s
float64 output_speed                   # 输出拨弹速度，未建议开火时记为 0，单位发/s
float64 speed_variation                # 本次输出速度减上次输出速度，单位发/s
float64 speed_second_difference        # 本次速度变化量减上次速度变化量，单位发/s
float64 total_variation                # 统计窗口内各次输出速度变化量的绝对值之和，单位发/s
bool control_enabled                   # 是否对指令应用热量限制
uint8 speed_limit_hz                   # 热量上限速率，0 禁止、离线为 20，单位发/s，旁路时仅供参考
uint8 requested_speed_hz               # 热量限制前的误差调速请求，独立于开火许可，无效参考为 0

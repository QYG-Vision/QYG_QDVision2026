uint8 game_status                       # 裁判系统比赛阶段/状态码
int16 blood                            # 本机器人当前血量，单位 HP
int16 outpost_hp                       # 己方前哨站当前血量，单位 HP
OperatorCommand operator_command       # 操作手下发给哨兵的战术指令集合

# 哨兵电控转发的 17 mm 枪口裁判数据；仅 heat_valid 为 true 时使用三个数值字段。
uint16 barrel_heat                     # 当前枪口实时热量
uint16 heat_limit                      # 枪口热量上限
uint16 cooling_value                   # 每秒冷却值，单位热量/s
uint16 heat_age_ms 65535               # 电控接收 0x0202 至组包的毫秒数，65535 表示未知
bool heat_valid                        # 热量、上限与冷却值有效且未过期
bool bullet_speed_valid                # SerialReceiveData.bullet_speed 来自裁判实测
bool referee_online                    # 底盘裁判系统链路在线且转发未超时

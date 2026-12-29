# armor_solver

## 装甲板 V2 TinyMPC

规划器使用与同济实现一致的双积分模型、10 ms 步长和 100 点参考窗口，yaw、pitch 分轴运行 TinyMPC，并输出窗口中点的绝对角度、角速度和角加速度。规划器用参考轨迹首点初始化。MPC 按规划误差和切板保护给出开火建议，误差系统按对齐后的实测姿态请求拨弹速度，热量模块再限速或撤销建议。

参数位于 [armor_solver_params.yaml](../../rm_bringup/config/node_params/armor_solver_params.yaml)。修改 MPC 配置后重启节点。

## qd::ArmorSolverNode

装甲板跟踪与解算节点

### 调试曲线

在 Foxglove 中导入 [中文布局](../../../foxglove/qd2026_vehicle_debug_layout.json)，先打开「综合调试」。
默认命名空间为空，配置了命名空间时需给布局中的话题加相同前缀。[PlotJuggler 预设](../../../plot.xml) 使用同一组字段。

| 话题 | 消息类型 | 对应时刻 | 重点观察 |
| --- | --- | --- | --- |
| `/armor_solver/debug` | `SolverDebug` | 指令决策 | 双轴 RMS、持续偏差、波动、拨弹、热量、弹道 |
| `/armor_solver/track` | `TrackingDebug` | 姿态反馈采样 | 同一时刻的独立期望、MPC 参考、规划、实测和误差分解 |
| `/armor_solver/ekf` | `EkfDebug` | 图像采样 | 每块已采用板的观测、预测、新息及整车后验 |
| `/armor_solver/vision_delay` | `VisionDelay` | 原始图像时间戳 | 每个取出帧的视觉处理耗时，独立于串口 |
| `/armor_solver/delay` | `LatencyDebug` | PC 成功提交串口 | 实测延迟与配置值 |

以上调试话题均使用 SensorDataQoS，按订阅发布。调试角度用度、角速度用 °/s、耗时用 ms。
`target`、`measurement`、`cmd_gimbal`、`serial/receive` 的角度仍使用弧度制。
更新后需要同步使用新消息定义和布局。旧包保留原话题、字段和单位，不能直接套用新布局。
需要复盘时可参考[录包清单](../../../自瞄上车测试步骤.md)，默认自动录包未包含这些话题。

### 综合调试

一条 `debug` 记录一次决策，角度与 RMS 取当前连续选板区间内最近的有效对齐反馈。
同一反馈可供多次决策使用。要按反馈样本统计误差，应使用 `track`。
画面中没有有效浮点数据时用 NaN 留空，以区分无数据和真实的零值。

| 问题 | 同屏对照的字段 | 读法 |
| --- | --- | --- |
| 目标是否发生变化 | `id`、`tracking`、`plate`、`distance` | 板位未知为 −1。距离单位 m，有对齐样本时取插值距离，否则用本轮预测距离 |
| 是否一直偏向一侧 | `yaw_err`、`yaw_mean`、`pitch_err`、`pitch_mean` | 对比瞬时误差和窗口内有符号均值 |
| 偏差还是波动 | `rms`、`bias`、`jitter`、`rms_span_ms` | 双轴角度单位为度，统计时长为 ms，首个样本的时长为 0 |
| 对应多少毫米 | `yaw_mm`、`pitch_mm`、`distance` | 每轴按 1000 × 距离(m) × tan(该轴角差) 投影，角差绝对值达到 90° 时留空 |
| 为什么降速 | `feed_target`、`feed_req`、`feed_max`、`feed` | 依次为 RMS 目标、平滑后的整数请求、热量上限和最终有效建议，单位发/s |
| 为什么没开火 | `fire`、`reason`、`heat_state`、`heat`、`heat_max` | 先看主要原因，再对照热量状态和上限 |
| 补偿是否合理 | `bullet_speed`、`ballistic`、`offset` | 本轮使用的弹速(m/s)、弹道仰角增量和手动 pitch 补偿(°，向上为正) |

`reason` 按决策顺序给出一个原因。失去目标为 `no_target`，规划无效为 `plan_failed`，
上游没有开火建议为 `mpc_hold`。热量导致停火或降速时显示 `heat_wait`、`overheat`、
`heat_stale`、`heat_invalid` 或 `heat_limit`。其余情况可见 `fixed_rate`、`waiting_feedback`、
`feedback_timeout`、`warming_up` 或 `normal`。预热和等待反馈会影响调速，是否建议开火以 `fire` 为准。

### 云台跟随和双轴 RMS

* `track.yaw`、`track.pitch` 的 `ref` 为独立期望角，对应 `cmd_gimbal.exp_yaw/exp_pitch`。
  它保留图像年龄、预计发送耗时、飞行时间、弹道和手动角度修正。只有 `mpc_ref` 包含额外前移。
  `plan` 为 MPC 输出，`actual` 为电控反馈。Yaw 取最短角差，Pitch 向下为正。
* `plan_err = mpc_ref − plan`，`track_err = plan − actual`，`err = ref − actual`。
  两条参考不同时，前两项之和不再等于 `err`。`track` 中的 `rmse` 保留近一秒的单轴等权诊断。
* 使用同一目标、同一坐标系内连续有效的规划。按指令参考时刻插值，不外推，不跨板插值。
  规划间隔超过 20 ms、时间倒退、失效或更换目标时重置。最多暂存 64 条领先最新规划不超过 20 ms 的反馈。
  无效姿态、使用接收时间代替采样时间、重复或乱序的反馈不产生跟踪样本。
* `debug.rms` 使用调速窗口 `statistics_window_ms`。每次反馈代表从上次采样到本次的区间，
  只累计与窗口 (t − W, t] 重叠的时长。首个样本暂用瞬时误差。毫米投影只供观察。
* `bias = hypot(yaw_mean, pitch_mean)`，`jitter` 是减去两轴各自均值后的合成 RMS。
  `rms² = bias² + jitter²`。固定偏差和正负等幅波动只要 RMS 相同，速度目标就相同。
* `feedback_timeout_ms` 同时限制反馈采样年龄与接收间隔。`accuracy_manager.debug` 仅控制
  综合页显示，已启用的调速无需订阅调试话题。参数约每 50 ms 检查一次。

### EKF 观测

`seen` 和 `used` 是本帧同号板数和采用板数。每块被采用的板发布一条记录，没有采用观测时没有记录。
在「EKF 观测」页按 `plate` 选择板位，比较 `pnp_yaw`、`obs_yaw`、`pred_yaw`。
`err_yaw` 是板面朝向残差，`err_bearing` 和 `err_pitch` 是板中心方位与俯仰残差，`err_dist` 是距离残差(m)。
`maha` 是对应板的马氏距离平方。双板联合更新时两条消息共享八维 `nis` 和后验 `r`、`dr`、`wz`，
单板的 `nis` 为四维。车体中心位置和线速度见 `/armor_solver/target`。

### 延迟分析

#### 每帧的视觉处理

在 Foxglove 或 PlotJuggler 打开「视觉延迟」，先看 `/armor_solver/vision_delay` 的
`vision_avg` 和 `vision_p95`，出现尖峰时再看同一帧的各段耗时。求解节点按取出的共享帧发布，
无需物理串口或稳定锁定，回放时测到的是本次运行的处理耗时。

| 字段（时长均为 ms） | 计时范围 |
| --- | --- |
| `input` | 原图时间戳到公共检测入口的 ROS 时间差，含取图和格式转换等开销，图像戳无效或超前时为 NaN |
| `detect`、`pnp` | 检测器调用（含内部前后处理）、检测端位姿提取 |
| `queue`、`lock_wait` | 检测结果写入共享槽到被取出、等待求解状态锁 |
| `tf`、`yaw_pnp`、`tracker` | 各板坐标变换累计时间（含等待）、朝向优化、跟踪器初始化或更新 |
| `other` | 剩余开销，含检测端调试绘图、发布、图像拷贝和目标组装 |
| `vision` | 进入公共检测流程到写入目标缓存的同机单调时钟耗时，等于上述分段之和，不含 `input` |
| `vision_avg`、`vision_p95`、`count` | 按写入时刻统计近一秒完成帧的均值、P95 和帧数，含未锁定帧 |

`frame` 是进程内共享帧序号。共享槽只保留最新帧，被覆盖的帧没有处理记录。
`complete` 表示写入了目标缓存，`tracking` 表示该缓存当前可供跟踪。
TF 失败时保留已执行的耗时，`complete=false`、`vision=NaN`，不更新目标或计入完成帧。
输入年龄依赖相机时间戳定义，无法单独分离真实曝光和传输时间。跟踪计算耗时也不能代表滤波响应滞后。

#### 每条指令的提交耗时

`/armor_solver/delay` 由物理串口节点发布，只统计完整写入成功的有效自瞄指令。解算和串口节点应运行在同一台 PC 上。
无订阅、使用虚拟串口、没有有效指令或写入失败时无新样本。

| 字段（ms） | 含义 |
| --- | --- |
| `image` | 图像时间戳到解算开始，按 ROS 时钟计，预测时已计入 |
| `wait` | 本帧写入缓存到这次解算开始，含后续锁占用、定时器调度和旧帧复用 |
| `solve` | 完整一次 solve() 耗时，已包含在 send 内 |
| `mpc` | 两轴 tiny_solve 耗时之和，已包含在 solve 内 |
| `post`、`dispatch`、`serial` | 解算结束到发布前、发布前到串口发送函数入口、编码及写入到提交成功 |
| `send` | 解算开始到 PC 串口提交成功，按同机单调时钟计 |
| `pc`、`pc_avg`、`pc_p95` | 检测入口到 PC 串口提交成功的单调时钟实测值，以及近一秒按有效指令统计的均值和 P95 |
| `total` | image + send，不包含后续传输和云台响应 |
| `send_avg`、`send_p95` | 近一秒 send 的均值和第 95 百分位数 |
| `total_avg`、`total_p95` | 近一秒逐条总延迟的均值和第 95 百分位数 |
| `config` | 规划参考时刻减解算开始时刻，用于核对固定延迟配置 |
| `residual` | send − config，正值表示本条提交比预估晚 |
| `extra` | 本条指令使用的人工额外外推量，秒换算为毫秒，不计入实测延迟 |

用 `frame` 关联两个话题，同一帧可以对应多条指令。`pc = vision + wait + send`，
程序直接用提交和检测入口的单调时钟读数求差，不依赖原图时间戳来计算这段时长。两种时钟同速且没有跳变时，
`image ≈ input + vision + wait`。分段齐全时 `send = solve + post + dispatch + serial`。
缺失分段显示 NaN。请勿把 `vision`、`wait` 或 `mpc` 再加到 `total` 上。

每次成功提交计一个样本，同一图像的多次解算分别计数。只用 `send_avg / 1000` 核对
`solver.predict2send_delay`（秒），P95 用于排查尖峰。该参数还改变规划参考时刻，监测不会自动写回。
`solver.additional_prediction_time` 只额外外推 MPC 参考。独立评价角及指令时间戳均不随它移动。
`serial_driver.timestamp_offset` 修正反馈和 TF 的时间标签，仅在独立标定表明有固定偏差时调整。

更新 `TrackingAxis` 和 `SolverDebug` 后，先编译 `rm_interfaces`，再同步重编译
使用这些接口的节点并重新导入调试布局。串口协议保持不变。

### 拨弹速度与热量控制

本仓库的 `armor_solver_params.yaml` 已开启 `accuracy_manager.control_feed_rate`。
旧配置缺少此参数时默认关闭。可执行
`ros2 param set /armor_solver accuracy_manager.control_feed_rate false` 将请求固定为 0 发/s，
保留按需误差统计。将参数设为 `true` 恢复调速。

* `feed_target = 20 / (1 + (rms / half_rate_rms_deg)²)`。半速尺度初值 0.2°，尚未实车标定。
  当 RMS 为 0°、0.1°、0.2°、0.4° 时，目标依次为 20、16、10、4 发/s。
* 新目标收到有效反馈后，初始请求上限为 3 发/s。降速立即生效，满窗且有至少两个有效时间区间后
  才开始升速。每条新反馈将剩余速度差缩小到原来的 `exp(−Δt / W)`，W 沿用统计窗口。
  Δt 只计算满窗后的有效反馈时间，刚好满窗时不提前加速。
  内部保留小数，输出时四舍五入。重复发布指令不会加快升速。
* 同目标切板后清除旧板误差，保留升速进度。两条参考异板或还没有新板反馈时，请求为 0。
  首个新板样本就能限制保留的速度。换目标、换坐标系、规划中断、反馈超时、姿态失效、
  时间戳回退、切换调速开关或修改统计参数后重新起步。
* 关闭误差系统或调速、参考无效时，请求也为 0。速度和 `fire_advice` 独立。

仓库配置同时开启 `heat_manager.enable` 和 `heat_manager.control_feed_rate`。每条指令按下表检查。
热量模块只能降速或撤销开火建议。关闭 `control_feed_rate` 保留监测，关闭 `enable` 则整个热量模块停用。
两种情况下都沿用上游请求和开火建议。旧配置缺少热量控制开关时默认仅监测。

| 状态 | 热量侧处理 |
| --- | --- |
| 0 UNINITIALIZED | 尚无电控反馈，暂停开火 |
| 1 NORMAL | 按误差请求调速，受剩余整发数限制 |
| 2 WARNING | 在余量限速基础上再限制到每秒冷却值除以 10 向下取整，达到热量上限停火 |
| 3 OVERHEAT | 已超过上限，停火 |
| 4 STALE | 在线热量数据过期或电控反馈断流，暂停开火 |
| 5 INVALID | 在线但热量无效、年龄未知或上限为零，暂停开火 |
| 6 OFFLINE | 电控明确上报裁判离线，沿用误差请求和原开火建议 |

电控反馈断流达到 `feedback_timeout_ms` 后转为 4，即使最后一帧上报离线。在线且年龄已过期时，
即使电控清除了热量有效位也按 4 处理。新反馈到达后按最新状态重新判断。

按现有模型每发增加 10 点热量。先从剩余热量扣除 `reserve_heat`（默认额外留 10 点），再除以 10
向下取整得到整发数。将整发数除以 `rate_limit_window_ms` 换算后的秒数并向下取整，最多 20 发/s，不预支未来冷却。
预警区再按冷却速率限速。任一上限不足 1 发/s 时撤销开火建议。反馈超时和限速窗口默认均为 300 ms。
若限速窗口短于反馈超时，断流期间可能在停火前耗尽余量，需结合延迟验证。

用 `warning_enter_ratio` 替换旧配置 `warning_ratio`，默认达到 85% 进入预警，降至
`warning_exit_ratio`（默认 80%）退出。区间内保持上次有效状态，反馈异常期间保留预警记忆。
退出阈值等于进入阈值时关闭回差，高于进入阈值时会告警并按相等处理。
例如从低热量开始，上限 260、每秒冷却 30，误差请求 16 发/s 时，热量 220 允许 10 发/s，221 允许 3 发/s，241 停火。
回落至 220 时仍限制到 3 发/s，降到 208 才解除冷却限速。
协议没有逐发事件，预留量需要结合实际供弹延迟验证。

综合页的 `feed` 在禁止开火时为 0。协议字段 `/armor_solver/cmd_gimbal.feed_rate_hz`
在热量限速为零且控制开启时也为 0。仅规划器不建议开火时，协议速度可以非零。
判断开火建议需看 `fire_advice`，实际速度需由电控确认。
`heat_manager.debug` 关闭或热量模块停用时，综合页的热量和允许速度留空，`heat_state` 为 −1。
仅关闭热量控制时仍显示热量允许速度，作为旁路参考。

### 订阅话题

*  `armor_detector/armors` (`rm_interfaces/msg/Armors`) - 识别到的装甲板信息

  
### 参数 

跟随 RMSE、整车 EKF 诊断和结果图按订阅独立启用。MPC 全窗口轨迹及求解器诊断只保留在内部，ROS 仅展示对齐的角度和误差。

* `target_frame` 和 `gimble_frame` 指定目标与云台坐标系。
* `ekf.lmtd_top_model` 配置整车模型。当前跟踪 ID 仅有一块观测板时，`single_armor_r_scale` 放大整车 EKF 观测方差。按匹配前数量判定，倍率必须有限且不小于 1。
* `ekf.armor_model` 已移除。整车 EKF 仍直接接收单板和多板观测。Target 不再包含 position_armor 和 velocity_armor。
* `tracker` 下的 `max_match_distance`、`max_match_yaw_diff` 控制匹配，`tracking_thres`、`lost_time_thres` 和 `filter_reset_dt_thres` 控制跟踪状态与长间隔重置。
* `solver.predict2send_delay` 和 `solver.additional_prediction_time` 均以秒计。前者同时用于参考时间戳。
* `solver.mpc` 保留三项权重、两轴加速度限制、规划误差阈值、切板保护时间和高级参数 `max_iterations`。固定窗口、步长和验收容差沿用 `AxisMpc::Config` 默认值。
* 当前只支持 MPC。旧配置中的 `enabled: false` 不再禁用规划，部署前请移除该覆盖项。
* 补偿器使用自身默认的重力、迭代次数和 RK4 数值参数。
* `resource_monitor` 暂存待实测装填量。反馈与目标超时归入后续跟踪监测设计，当前没有启用超时判据。

* `solver.compensator_type` (`string`, default: "ideal") - 补偿器类型，可选 `ideal` / `resistance` / `ceres`
* `solver.resistance` (`double`, default: 0.001) - 空气阻力

弹速直接采用 `/serial/receive.bullet_speed`，视觉不再设置弹速参数或二次滤波。收到首个有效弹速前不会进行弹道补偿或建议开火。


## ExtendedKalmanFilter

$$ x_c = x_a + r * cos (\theta) $$
$$ y_c = y_a + r * sin (\theta) $$

$$ x = [x_c, y_c,z, yaw, v_{xc}, v_{yc},v_z, v_{yaw}, r]^T $$

参考 OpenCV 中的卡尔曼滤波器使用 Eigen 进行了实现

[卡尔曼滤波器](https://zh.wikipedia.org/wiki/%E5%8D%A1%E5%B0%94%E6%9B%BC%E6%BB%A4%E6%B3%A2)

![](docs/Kalman_filter_model.png)

考虑到自瞄任务中对于目标只有观测没有控制，所以输入－控制模型 $B$ 和控制器向量 $u$ 可忽略。

预测及更新的公式如下：

预测：

$$ x_{k|k-1} = F * x_{k-1|k-1} $$

$$ P_{k|k-1} = F * P_{k-1|k-1}* F^T + Q $$

更新:

$$ K = P_{k|k-1} * H^T * (H * P_{k|k-1} * H^T + R)^{-1} $$

$$ x_{k|k} = x_{k|k-1} + K * (z_k - H * x_{k|k-1}) $$

$$ P_{k|k} = (I - K * H) * P_{k|k-1} $$

## Tracker

参考 [SORT(Simple online and realtime tracking)](https://ieeexplore.ieee.org/abstract/document/7533003/) 中对于目标匹配的方法，使用卡尔曼滤波器对单目标在三维空间中进行跟踪

在此跟踪器中，卡尔曼滤波器观测量为目标在指定惯性系中的位置（xyz），状态量为目标位置及速度（xyz+vx vy vz）

在对目标的运动模型建模为在指定惯性系中的匀速线性运动，即状态转移为 $x_{pre} = x_{post} + v_{post} * dt$

目标关联的判断依据为三维位置的 L2 欧式距离

跟踪器共有四个状态：
- `DETECTING` ：短暂识别到目标，需要更多帧识别信息才能进入跟踪状态
- `TRACKING` ：跟踪器正常跟踪目标中
- `TEMP_LOST` ：跟踪器短暂丢失目标，通过卡尔曼滤波器预测目标
- `LOST` ：跟踪器完全丢失目标

工作流程：

- init：

  跟踪器默认选择离相机光心最近的目标作为跟踪对象，选择目标后初始化卡尔曼滤波器，初始状态设为当前目标位置，速度设为 0

- update:

  首先由卡尔曼滤波器得到目标在当前帧的预测位置，然后遍历当前帧中的目标位置与预测位置进行匹配，若当前帧不存在目标或所有目标位置与预测位置的偏差都过大则认为目标丢失，重置卡尔曼滤波器。
  
  最后选取位置相差最小的目标作为最佳匹配项，更新卡尔曼滤波器，将更新后的状态作为跟踪器的结果输出

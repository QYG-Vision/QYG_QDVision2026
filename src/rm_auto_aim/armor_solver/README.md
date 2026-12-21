# armor_solver

## 装甲板 V2 TinyMPC

规划器使用与同济实现一致的双积分模型、10 ms 步长和 100 点参考窗口，yaw、pitch 分轴运行 TinyMPC，并输出窗口中点的绝对角度、角速度和角加速度。规划器用参考轨迹首点初始化。MPC 按规划误差和切板保护给出开火建议，误差系统按对齐后的实测姿态请求拨弹速度，热量模块再限速或撤销建议。

参数位于 [armor_solver_params.yaml](../../rm_bringup/config/node_params/armor_solver_params.yaml)。修改 MPC 配置后重启节点。

## qd::ArmorSolverNode

装甲板识别节点

### 发布话题 

* `armor_solver/mpc_debug` (`rm_interfaces/msg/MpcSummary`) - 当前规划中点与规划误差，不含数组
* `armor_solver/mpc_detail` (`rm_interfaces/msg/MpcDebug`) - 原完整窗口及求解诊断，按需订阅
* `armor_solver/tracking_debug` (`rm_interfaces/msg/TrackingDebug`) - 对齐到反馈时刻的角度、位置误差和角速度误差
* `armor_solver/tracking_rmse` (`rm_interfaces/msg/TrackingRmse`) - 最近一秒的分轴 RMSE、样本数和覆盖时长
* `armor_solver/accuracy_debug` (`rm_interfaces/msg/AccuracyDebug`) - 当前两轴瞄准误差、随距离变化的角度容差和窗口合格率
* `armor_solver/heat_debug` (`rm_interfaces/msg/HeatDebug`) - 热量状态、误差调速请求、热量限速和实际建议值
* `armor_solver/target` (`rm_interfaces/msg/Target`) - 整车估计的状态
* `armor_solver/measurement` (`rm_interfaces/msg/Measurement`) - EKF的输入观测量
* `armor_solver/ekf_update_debug` (`rm_interfaces/msg/EkfUpdateDebug`) - 每次整车 EKF
  更新前后的单板诊断记录；双板帧会按更新顺序发布两条
* `armor_solver/cmd_gimbal` (`rm_interfaces/msg/GimbalCmd`) - 云台控制指令

### 视觉延迟监测

Foxglove 订阅 `/armor_solver/latency_debug`（`rm_interfaces/msg/LatencyDebug`，SensorDataQoS）。
话题由哨兵串口节点发布。解算与串口节点需在同一台 PC 上运行。只统计完整写入成功的
有效自瞄指令。无订阅时不计算窗口统计。虚拟串口、无目标、无效参考和写入失败时没有新样本。

| 字段（ms） | 含义 | 调参用途 |
| --- | --- | --- |
| `image_age_ms` | 图像时间戳到本轮解算开始，ROS 时钟 | 解算逐帧计入，不再手填 |
| `solve_to_send_ms` | 解算开始到 PC 成功提交 40 字节，用同机单调时钟计时 | 与 `configured_delay_ms` 同图查看 |
| `image_to_send_ms` | 两段之和 | 排查总延迟，不能再叠加到预测时间 |
| `solver_time_ms` | 完整 `solve()`，已包含在第二段 | 区分解算本身与之后的处理、调度和写入 |

每次成功提交计一个样本，同一图像的多次解算分别计数。查看 `sample_count` 和最近一秒的
`*_mean_ms`、`*_p95_ms`。总延迟 P95 按逐帧总值统计。消息时间戳表示 PC 提交时刻，
不能证明 MCU 已收到指令。端到端测量不含后续传输和云台响应。

配置保持手动。先在正常负载下观察多个稳定窗口，仅用 `solve_to_send_mean_ms / 1000`
核对 `solver.predict2send_delay`（秒），P95 用于排查尖峰。该参数还改变目标预测和规划参考时刻，
改动前应确认旧值是否包含其他补偿。监测不会自动写回。
`solver.additional_prediction_time` 只额外外推目标。`serial_driver.timestamp_offset`
修正反馈和 TF 的时间标签，仅在独立标定表明有固定偏差时调整。

计时元数据追加在 ROS `GimbalCmd` 中，更新时需同步重编译消息包和所有使用该类型的节点。
电控协议不变，旧版 `GimbalCmd` 录包不能直接假定兼容。

### 跟踪诊断

日常绘图使用 [plot.xml](../../../plot.xml) 的 MPC 页。Foxglove 中将 tracking_debug 的 reference_yaw、planned_yaw、actual_yaw 放在同一图，Pitch 同理。两条 tracking 话题用相同的反馈采样时间，角度为 rad，角速度为 rad/s。mpc_debug 的 header 是规划生成时刻，plan_stamp 是参考时刻，不能把生成时刻直接当反馈采样时刻。

* plan_error 表示参考减规划，error 表示规划减实测，total_error 表示参考减实测。Yaw 用最短角差。
* 仅使用同一目标和坐标系的连续有效规划。按指令 header 时间在相邻中点间线性插值，Yaw 沿最短弧插值，不外推。精确命中时 plan_gap_ms 为 0。诊断假定两端时间和角度约定一致，不校正硬件延迟。
* 规划间隔超过 20 ms、规划时间倒退、规划失效、目标或坐标系变化、退出自瞄或跟踪和合格率诊断都无需数据时清空历史。反馈领先最新规划不超过 20 ms 时可等待后续规划，最多保留 64 条。无匹配、无效姿态、时间戳回退到 PC 接收时刻、重复或乱序反馈不生成误差样本。
* 同一辆车切板时不在两块板之间插值。反馈采样时刻越过切板点后重新统计，提前生成的未来切板规划不会中断当前板的统计。
* 每个有效反馈等权，窗口为 (t - 1 s, t]。sample_count 和 span_ms 指示实际覆盖。只订阅 RMSE 也能独立统计。停更时旧值不能当作新样本。
* 拨弹调速只使用对齐的角度误差和距离，不依赖角速度或 RMSE 统计。需要整段轨迹时另订阅 mpc_detail。

### 全局瞄准误差与合格率

在 Foxglove 中单独订阅 `/armor_solver/accuracy_debug`（SensorDataQoS）即可。
节点约每 50 ms 检查 `accuracy_manager` 参数。开启 `enable` 和 `control_feed_rate` 后持续统计，
无需订阅。调试话题仅在 `debug` 开启且有订阅时发布。合格率只评价云台指向的跟随精度，
实际落点还受目标预测、标定和弹道等影响。

1. 先核对延迟和角度方向，独立标定 `solver.angle_offset` 六列补偿表。保持补偿量固定后再调全局容差。
2. 查看同一反馈时刻的 `yaw_total_error`、`pitch_total_error`（参考减实测，rad）和 `distance_m`。
   距离取相邻规划中点的预测装甲板三维距离，按对齐角度时使用的时间比例插值。
3. `horizontal_tolerance_mm`、`vertical_tolerance_mm` 分别是所有距离共用的水平、垂直单边容差。
   每轴角度上限为 `atan2(单边容差毫米值 × 0.001, distance_m)`。两轴误差绝对值均不超过各自上限时
   `sample_pass=true`。速度不参与判断。示例配置 40 mm、20 mm 和各时间参数都需实测确认。
4. `statistics_window_ms` 控制窗口 (t − W, t]。每条有效反馈等权，`pass_ratio = pass_count / sample_count`。
   例如 20 条中 16 条合格时为 0.8。先看 `sample_valid` 和 `window_ready`，再比较合格率。
   `warming_up` 时为暂算值。连续统计满一窗且窗内至少有两个样本才进入 `ready`。
5. 换目标、切板、规划中断、停止监测或在线改变数值参数会清空窗口。`feedback_timeout_ms` 限制
   反馈采样年龄及有效反馈间隔。没有有效样本时按约 20 Hz 报告 `no_reference`、`waiting_feedback`
   或 `feedback_timeout`，此时 `sample_valid=false`、`pass_ratio=NaN`。有效的 0 表示窗口内全部未通过。

在线调整时使用 `ros2 param set /armor_solver accuracy_manager.horizontal_tolerance_mm 40.0`
这样的浮点参数命令。调速开启时，改变容差和统计窗口会影响后续速度。

### 拨弹速度与热量控制

本仓库的 `armor_solver_params.yaml` 已开启 `accuracy_manager.control_feed_rate`。
旧配置缺少此参数时默认关闭。可执行
`ros2 param set /armor_solver accuracy_manager.control_feed_rate false` 将请求固定为 1 发/s，
保留按需误差统计。将参数设为 `true` 恢复调速。

* 有效参考下，同一块板的窗口就绪后，`feed_rate_hz = round(1 + 19 × pass_ratio)`。
  例如 50% 对应 11 发/s，80% 对应 16 发/s，100% 对应 20 发/s。
* 关闭误差系统或调速、窗口预热、规划切板后反馈尚未跟上、反馈超时时用 1 发/s。
  每条指令都检查反馈年龄。无效参考输出 0。速度和 `fire_advice` 独立，1 发/s 不表示禁止开火。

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

联调时对照三个话题，均为指令或统计值，实际拨弹速度需由电控确认。

* `/armor_solver/accuracy_debug` 查看 `window_ready`、`pass_ratio` 和两轴误差。
* `/armor_solver/heat_debug` 查看 `status`、`reason`、`requested_speed_hz`、`speed_limit_hz`。
  `input_speed` 和 `output_speed` 分别按上游和最终开火建议计数，未允许开火时对应值为 0。
* `/armor_solver/cmd_gimbal` 查看最终 `fire_advice` 和 `feed_rate_hz`。热量禁止开火时，
  有效参考保留协议最低速度 1，必须以 `fire_advice=false` 停火。

### 订阅话题

*  `armor_detector/armors` (`rm_interfaces/msg/Armors`) - 识别到的装甲板信息

  
### 参数 

Foxglove 或录包工具订阅对应话题时，节点才发布 MPC 诊断、采集整车 EKF 更新记录或排队绘制结果图。三项独立按需启用，无需 YAML 调试开关。MPC 内部仍保留求解诊断数据。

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

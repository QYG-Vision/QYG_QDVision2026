# armor_solver

## 装甲板 V2 TinyMPC

规划器使用与同济实现一致的双积分模型、10 ms 步长和 100 点参考窗口，yaw、pitch 分轴运行 TinyMPC，并输出窗口中点的绝对角度、角速度和角加速度。规划器用参考轨迹首点初始化。哨兵的开火建议由节点统一计算。MPC 负责运动参考，当前板的实测姿态和动态容差决定是否对准，热量和数据有效性独立检查。

参数位于 [armor_solver_params.yaml](../../rm_bringup/config/node_params/armor_solver_params.yaml)。修改 MPC 配置后重启节点。

## qd::ArmorSolverNode

装甲板跟踪与解算节点

### 调试曲线

在 Foxglove 中导入 [中文布局](../../../foxglove/qd2026_vehicle_debug_layout.json)，先打开「综合调试」。
默认命名空间为空，配置了命名空间时需给布局中的话题加相同前缀。[PlotJuggler 预设](../../../plot.xml) 使用同一组字段。

| 话题 | 消息类型 | 对应时刻 | 重点观察 |
| --- | --- | --- | --- |
| `/armor_solver/debug` | `SolverDebug` | 指令决策 | 最终许可、未放行原因、瞬时误差与容差、热量、弹道 |
| `/armor_solver/track` | `TrackingDebug` | 姿态反馈采样 | 同一时刻的独立期望、MPC 参考、规划、实测和误差分解 |
| `/armor_solver/ekf` | `EkfDebug` | 图像采样 | 每块已采用板的观测、预测、新息及整车后验 |
| `/armor_solver/vision_delay` | `VisionDelay` | 原始图像时间戳 | 每个取出帧的视觉处理耗时，独立于串口 |
| `/armor_solver/delay` | `LatencyDebug` | PC 成功提交串口 | 实测延迟与配置值 |

以上调试话题均使用 SensorDataQoS，按订阅发布。调试角度用度、角速度用 °/s、耗时用 ms。
`target`、`measurement`、`cmd_gimbal`、`serial/receive` 的角度仍使用弧度制。
更新后需要同步使用新消息定义和布局。旧包保留原话题、字段和单位，不能直接套用新布局。
需要复盘时可参考[录包清单](../../../自瞄上车测试步骤.md)，默认自动录包未包含这些话题。

### 综合调试

先看 `/armor_solver/debug.fire`，它与节点发出的 `cmd_gimbal.fire_advice` 一致。
如果是 false，查看 `reason`。超差、数据过期、热量受限都会撤销建议。
`tolerance_fire` 只表示当前板和姿态有效、误差在容差内。它可以在热量阻止放行时保持 true。
建议与拨弹请求独立编码，收到建议不代表电控已经执行。

| 观察量 | 含义 |
| --- | --- |
| `yaw_err`、`pitch_err` | 同一 IMU 采样时刻的独立期望角减实测角，度 |
| `yaw_tolerance`、`pitch_tolerance` | 对齐时刻两轴允许的误差幅值，度 |
| `tolerance_ratio` | 两轴绝对误差除以各自容差，取大值。严格小于 1 通过 |
| `sample_age_ms` | 从反馈采样至本次决策的时间，ms |
| `future_facing` | 含提交后执行延迟的同板到达面对角，度。调速取其绝对值 |
| `plate`、`distance` | MPC 参考板号和本轮三维距离，m |
| `heat_fire`、`feed` | 热量许可与最终请求速度，发/s |

| 首个未通过原因 | 排查位置 |
| --- | --- |
| `no_target`、`target_unobserved`、`target_timeout` | 无目标、跟踪器暂丢、图像过期 |
| `plan_failed`、`invalid_tolerance` | 检查规划状态、弹速、板型、板面朝向和弹道 |
| `waiting_aim_feedback`、`waiting_feedback`、`feedback_timeout` | 检查自瞄模式、反馈时间戳和时效 |
| `plate_mismatch`、`waiting_plate_feedback` | 规划板和评价板不一致，或当前段尚无有效反馈 |
| `yaw_error`、`pitch_error` | 对应轴的绝对误差达到或超过容差 |
| `feed_invalid` | 检查角度边界和拨弹上下限及顺序 |
| `invalid_facing` | 同板未来位置或面对角无效，撤销建议并请求零速 |
| `normal` | 许可通过，仍需分别看速度请求和电控执行 |

### 哨兵实时容差

* 参考[吉大的动态容差实现](https://github.com/Fskaaaaaaaa/jlu_vision_26/blob/0dff17cf0e88afa4d69c6e230c3f8bb69f1cf707/src/auto_aim/armor_tracker/src/fire_controller.cpp#L20-L89)。
  `fire_ctrl_conf` 下的 `norm_dispersion_yaw_degree`、`norm_dispersion_pitch_degree`
  初值均为 0.5°，按本车散布标定，修改后重启节点。
* 评价板取 `exp_yaw/exp_pitch` 对应的预测到达板。取水平距离 D、板面与该板视线的夹角 θ，
  在板面半宽和半高中分别扣除 Dσ_y/cosθ 和 Dσ_p，散布角 σ 使用弧度。
  水平反解左右边缘，竖直使用与中心一致的弹道模型反解上下边缘。分别取两边较小的绝对角差，
  手动补偿只修正期望中心。1 号和双板平衡步兵使用 230×127 mm，基地及前哨站使用
  135×100 mm，普通小板使用 135×125 mm。
* 使用实际剩余容差，不再设置角度下限。任一轴剩余半尺寸或反解角差小于等于零，
  即使实际角差为零，也不放行。无效姿态、背面、无有效弹速或弹道失败仍阻止许可。
* `track.yaw` 和 `track.pitch` 中 `ref` 为独立期望角，`mpc_ref` 为含额外前移的 MPC 参考，
  `plan` 为规划结果，`actual` 为反馈。用于许可的 `err = ref − actual`，yaw 取最短角差，
  pitch 向下为正。`plan_err` 和 `track_err` 仅用于诊断。
* 按 IMU 采样时间对同一板段的两端参考角、两轴容差插值。无外推，规划间隔超过 20 ms、
  坐标系或目标变化时清空。切板、容差失效再恢复时只接受新段反馈，首个有效样本即可重新判断。
  回退时间戳、重复及乱序反馈不刷新许可。计算不依赖调试订阅。
* `fire_ctrl_conf.feedback_timeout_ms` 默认 20 ms，同时限制 IMU 采样年龄与本机接收年龄。
  `target_timeout_ms` 默认 100 ms，限制图像年龄。均为试验初值，按本车日志验证，可在线改动。
  暂时丢失时保留可用的运动参考并撤销开火许可。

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

PC 提交后的三项配置以毫秒为单位，初值 0 表示待测。修改后重启解算器。

| 参数 | 起止事件 |
| --- | --- |
| `solver.pc_to_mcu_ms` | PC 串口提交到电控收到并解析 |
| `solver.mcu_to_motor_ms` | 电控解析到拨弹电机实际开始响应 |
| `solver.motor_to_exit_ms` | 电机开始响应到出膛 |

三项之和影响 `future_facing` 及对应的拨弹请求。由同一图像状态出发，加图像年龄、`predict2send_delay`、
三段执行延迟，再迭代飞行时间。独立评价角、当前容差、MPC 参考时间戳保持原有时间基准。

### 拨弹速度与热量控制

在 `fire_ctrl_conf` 下在线调整四项参数。角度满足
`0 ≤ full_facing_deg < low_facing_deg ≤ 90`，速度满足
`0 ≤ min_feed_rate_hz ≤ max_feed_rate_hz ≤ 20`，单位分别为度和整数发/s。

默认满速角 20°，低速角 45°，频率 0～20 Hz。进入和离开使用同一条对称曲线。
将当前请求对应的同板未来面对角和边界统一换算成弧度，按投影面积归一化。

```text
u = clamp((cos(facing) - cos(low)) / (cos(full) - cos(low)), 0, 1)
feed = round(min_hz + (max_hz - min_hz) * u)
```

例如，许可通过时，默认配置下 ±20° 均为 20 Hz，±35° 均为 10 Hz，±45° 均为 0 Hz。
当频率请求舍入为 0 时许可仍可为真，电控应保持零速。撤销许可时请求始终为零。
**下限为 0 仍会在正对时请求上限。只观察许可时，上下限均设为 0。**
低速角只控制调速曲线，不触发切板。用同一条 `/armor_solver/debug` 消息里的
`future_facing`、`feed` 和 `fire` 对照预测和请求。

热量保护逐条检查指令，直接采用裁判系统反馈。在线有效时，放行条件为
`heat ≤ heat_max − reserve_heat − 10`，其中 10 是下一发的规则热量。
`reserve_heat` 初值为 20，供未反馈热量和停止响应使用。固定预留须用实测延迟验证，
同一条反馈在有效期内可能被多次使用。只在下一次官方反馈中确认冷却。

| 状态 | 处理 |
| --- | --- |
| 0 UNINITIALIZED | 未收到电控反馈，停火，`heat_wait` |
| 1 NORMAL | 余量充足，按未来面对角请求频率 |
| 2 LIMIT | 余量不足，停火，`heat_limit` |
| 3 OVERHEAT | 当前热量超过官方上限，停火，`overheat` |
| 4 STALE | 电控断流或在线热量过期，停火，`heat_stale` |
| 5 INVALID | 在线数据无效、年龄未知、上限为零或时间异常，停火，`heat_invalid` |
| 6 OFFLINE | 电控仍在明确上报裁判离线，只跳过热量检查 |

`heat_manager.feedback_timeout_ms` 默认 300 ms。先检查距最后一次电控反馈的时间，
达到超时即停火，包括最后一帧为离线的情况。在线时还要检查
`heat_age_ms`（电控组包时的年龄加上视觉接收后经过的时间），达到同一阈值也停火。
关闭 `heat_manager.control_fire` 仅监测，关闭 `heat_manager.enable` 停用热量模块，
两种情况均跳过热量保护。关闭 `debug` 只影响显示，热量曲线留空且状态为 −1。

任一条件不满足时，`fire_advice=false` 且 `feed_rate_hz=0`。实际执行情况仍以电控为准。

### 订阅话题

*  `armor_detector/armors` (`rm_interfaces/msg/Armors`) - 识别到的装甲板信息

  
### 参数 

跟踪曲线、整车 EKF 诊断和结果图按订阅独立启用。MPC 全窗口轨迹及求解器诊断只保留在内部，ROS 仅展示对齐的角度和误差。

* `target_frame` 和 `gimble_frame` 指定目标与云台坐标系。
* `ekf.lmtd_top_model` 配置整车模型。当前跟踪 ID 仅有一块观测板时，`single_armor_r_scale` 放大整车 EKF 观测方差。按匹配前数量判定，倍率必须有限且不小于 1。
* `ekf.armor_model` 已移除。整车 EKF 仍直接接收单板和多板观测。Target 不再包含 position_armor 和 velocity_armor。
* `tracker` 下的 `max_match_distance`、`max_match_yaw_diff` 控制匹配，`tracking_thres`、`lost_time_thres` 和 `filter_reset_dt_thres` 控制跟踪状态与长间隔重置。
* `solver.predict2send_delay` 和 `solver.additional_prediction_time` 均以秒计。前者同时用于参考时间戳。
* `solver.mpc` 保留三项权重、两轴加速度限制和高级参数 `max_iterations`。固定窗口、步长和验收容差沿用 `AxisMpc::Config` 默认值。
* 当前只支持 MPC。旧配置中的 `enabled: false` 不再禁用规划，部署前请移除该覆盖项。
* 补偿器使用自身默认的重力、迭代次数和 RK4 数值参数。
* `resource_monitor` 暂存待实测装填量。反馈与目标时效由实时容差模块检查。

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

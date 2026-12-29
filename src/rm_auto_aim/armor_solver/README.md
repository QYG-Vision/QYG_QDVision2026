# armor_solver

## 装甲板 V2 TinyMPC

规划器使用与同济实现一致的双积分模型、10 ms 步长和 100 点参考窗口，yaw、pitch 分轴运行 TinyMPC，并输出窗口中点的绝对角度、角速度和角加速度。规划器用参考轨迹首点初始化。MPC 按规划误差和切板保护给出开火建议，节点再按当前板的双轴 RMS 与手动上限决定是否放行。

参数位于 [armor_solver_params.yaml](../../rm_bringup/config/node_params/armor_solver_params.yaml)。修改 MPC 配置后重启节点。

## qd::ArmorSolverNode

装甲板跟踪与解算节点

### 调试曲线

在 Foxglove 中导入 [中文布局](../../../foxglove/qd2026_vehicle_debug_layout.json)，先打开「综合调试」。
默认命名空间为空，配置了命名空间时需给布局中的话题加相同前缀。[PlotJuggler 预设](../../../plot.xml) 使用同一组字段。

| 话题 | 消息类型 | 对应时刻 | 重点观察 |
| --- | --- | --- | --- |
| `/armor_solver/debug` | `SolverDebug` | 指令决策 | 双轴 RMS 与开火上限、瞬时角差和毫米偏差、开火判定、弹道 |
| `/armor_solver/track` | `TrackingDebug` | 姿态反馈采样 | 同一时刻的参考、规划、实测和误差分解 |
| `/armor_solver/ekf` | `EkfDebug` | 图像采样 | 每块已采用板的观测、预测、新息及整车后验 |
| `/armor_solver/vision_delay` | `VisionDelay` | 原始图像时间戳 | 每个取出帧的视觉处理耗时，独立于串口 |
| `/armor_solver/delay` | `LatencyDebug` | PC 成功提交串口 | 实测延迟与配置值 |

以上调试话题均使用 SensorDataQoS，按订阅发布。调试角度用度、角速度用 °/s、耗时用 ms。
`target`、`measurement`、`cmd_gimbal`、`serial/receive` 的角度仍使用弧度制。
`SolverDebug` 已用 `rms_limit` 取代两条分轴容差。部署时先重新编译 `rm_interfaces`，再编译 `armor_solver` 和其他使用该消息的节点。回看旧包时使用对应版本的消息定义和布局。
需要复盘时可参考[录包清单](../../../自瞄上车测试步骤.md)，默认自动录包未包含这些话题。

### 综合调试

一条 `debug` 记录一次决策，双轴 RMS 取当前连续选板区间内最新的有效统计。
同一反馈可供多次决策使用。要按反馈样本统计误差，应使用 `track`。
画面中没有有效浮点数据时用 NaN 留空，以区分无数据和真实的零值。

| 问题 | 同屏对照的字段 | 读法 |
| --- | --- | --- |
| 目标是否发生变化 | `id`、`tracking`、`plate`、`distance` | 板位未知为 −1。距离单位 m，有对齐样本时取插值距离，否则用本轮预测距离 |
| 误差是否放行 | `rms`、`rms_limit`、`rms_span_ms` | 上限为正且双轴 RMS 小于或等于上限时通过误差检查。有效时长以 ms 计 |
| 哪一轴偏得多 | `yaw_err`、`pitch_err` | 同一采样时刻的独立期望角减实测角，保留符号 |
| 对应多少毫米 | `yaw_mm`、`pitch_mm`、`distance` | 每轴按 1000 × 距离(m) × tan(该轴角差) 投影，角差绝对值达到 90° 时留空 |
| 为什么没开火 | `mpc_fire`、`fire`、`reason` | 规划建议、最终建议和首个拦截原因 |
| 补偿是否合理 | `bullet_speed`、`ballistic`、`offset` | 本轮使用的弹速(m/s)、弹道仰角增量和手动 pitch 补偿(°，向上为正) |

`reason` 按决策顺序给出一个原因。失去目标为 `no_target`，规划无效为 `plan_failed`，
规划未通过为 `mpc_hold`。轮腿沿用 40 字节发送、32 字节反馈，发送帧偏移 1 只反映最终开火建议。
轮腿不计算或下发拨弹速度。首次等待、切板后等待新样本、反馈超时或关闭误差系统均不放行。

### 手动设置 RMS 放行上限

在 [armor_solver_params.yaml](../../rm_bringup/config/node_params/armor_solver_params.yaml) 中设置
`accuracy_manager.rms_limit_deg`，单位为度。默认 `0.0` 只统计，已有有效样本且 MPC 允许时，
`reason` 显示 `rms_limit_unset`。填入正值后，超限显示 `rms_error`，通过全部检查时显示 `normal`。
首个同板有效样本即可判定，随后使用最近 50 ms 内的时间加权双轴 RMS。瞬时角差和毫米偏差只供诊断。

在默认命名空间下，可在已加载工作区环境的终端手动输入上限并对照 Foxglove「误差与开火」页。

```bash
read -r -p "双轴 RMS 放行上限（度，请输入小数） " rms_limit_deg
ros2 param set /armor_solver accuracy_manager.rms_limit_deg "$rms_limit_deg"
```

节点约每 50 ms 读取一次参数。只改上限会保留当前窗口，运行时设置不写回 YAML。
更改统计窗口或反馈超时后，需要重新收到有效反馈。

### 云台跟随和双轴 RMS

在 Foxglove「云台跟随」或 PlotJuggler「分轴跟踪」中看同一反馈采样时刻的四条角度曲线。Yaw 取最短角差，Pitch 向下为正。

| 字段 | 含义 |
| --- | --- |
| `ref` | 独立期望角，包含图像年龄、预计发送延迟和弹丸飞行时间 |
| `mpc_ref` | MPC 中点参考，额外计入 `solver.additional_prediction_time` |
| `plan` | 实际下发的规划角 |
| `actual` | 电控实测角 |

`plan_err = mpc_ref − plan`，`track_err = plan − actual`，`err = ref − actual`。
`debug.yaw_err`、`debug.pitch_err` 和双轴 RMS 都使用 `err`。额外前移只作用于 MPC 参考。
两条参考选中不同板时只发布跟踪曲线。任一参考切板都需要等待新的同板反馈，切走再切回也会重置窗口。

* 跟随曲线按反馈采样时刻插值，不外推、不跨板。切板、无效规划、时间倒退、间隔超过 20 ms 或更换目标时分段。
  无效姿态、使用接收时间代替采样时间、重复或乱序反馈不计入统计。
* `track` 的 `rmse` 是近一秒按样本等权计算的分轴总误差。综合页的 `rms` 用 `statistics_window_ms`
  内的有效时长加权。每个样本代表上次到本次采样的时间段，窗口左端只计重合部分，首个样本显示瞬时误差。
  以度为单位，`rms² = 平均(yaw.err² + pitch.err²) = bias² + jitter²`。两轴有符号均值为
  `yaw_mean`、`pitch_mean`，均值向量的长度为 `bias`，去掉均值后的波动为 `jitter`。实际覆盖时长见 `rms_span_ms`。
* `accuracy_manager.feedback_timeout_ms` 同时限制采样年龄和接收间隔。超时后不沿用前一帧误差。
  `accuracy_manager.debug` 控制综合页的误差显示，不影响跟随曲线和开火判定。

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
`solver.additional_prediction_time` 只额外外推 MPC 参考，独立期望和参考时间戳均保持不变。
`serial_driver.timestamp_offset` 修正反馈和 TF 的时间标签，仅在独立标定表明有固定偏差时调整。

本次新增 `VisionDelay`，并扩展了 `GimbalCmd` 和 `LatencyDebug`。部署时先编译 `rm_interfaces`，
再同步重编译 `rm_utils` 及所有使用这些接口的节点。新增计时字段仅用于本机 ROS 通信，不写入串口协议。

### 输入

检测结果从进程内共享帧读取，云台姿态与弹速来自 /serial/receive。
### 参数

跟随 RMSE、整车 EKF 诊断和结果图按订阅独立启用。MPC 全窗口轨迹及求解器诊断只保留在内部，ROS 仅展示对齐的角度和误差。

* `target_frame` 和 `gimble_frame` 指定目标与云台坐标系。
* `ekf.lmtd_top_model` 配置整车模型。当前跟踪 ID 仅有一块观测板时，`single_armor_r_scale` 放大整车 EKF 观测方差。按匹配前数量判定，倍率必须有限且不小于 1。
* `ekf.armor_model` 已移除。整车 EKF 仍直接接收单板和多板观测。Target 保留旧字段 position_armor 和 velocity_armor，但不再更新。
* `tracker` 下的 `max_match_distance`、`max_match_yaw_diff` 控制匹配，`tracking_thres`、`lost_time_thres` 和 `filter_reset_dt_thres` 控制跟踪状态与长间隔重置。
* `solver.predict2send_delay` 和 `solver.additional_prediction_time` 均以秒计。前者同时用于参考时间戳。
* `solver.mpc` 保留三项权重、两轴加速度限制、规划误差阈值、切板保护时间和高级参数 `max_iterations`。固定窗口、步长和验收容差沿用 `AxisMpc::Config` 默认值。
* 当前只支持 MPC。旧配置中的 `enabled: false` 不再禁用规划，部署前请移除该覆盖项。
* 补偿器使用自身默认的重力、迭代次数和 RK4 数值参数。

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

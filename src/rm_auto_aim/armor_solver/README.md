# armor_solver

## qd::ArmorSolverNode

装甲板识别节点

### 发布话题 

* `armor_solver/target` (`rm_interfaces/msg/Target`) - 整车估计的状态
* `armor_solver/measurement` (`rm_interfaces/msg/Measurement`) - EKF的输入观测量
* `armor_solver/cmd_gimbal` (`rm_interfaces/msg/GimbalCmd`) - 云台控制指令

消息里的原始角度字段仍按控制协议使用 rad，角速度使用 rad/s。为方便 Foxglove 观察，同一消息增加了 `yaw_deg`、`pitch_deg`、`exp_yaw_deg`、`exp_pitch_deg`、`yaw_diff_deg`、`pitch_diff_deg` 以及对应的 `*_deg_s` 字段。这些字段只用于显示，不参与串口编码。`target`、`measurement`、`serial/receive` 和 `ballistic_debug` 也提供同名的度制副本。

### 订阅话题

*  `armor_detector/armors` (`rm_interfaces/msg/Armors`) - 识别到的装甲板信息

  
### 参数 

* `debug` (`bool`, default: false) - 是否开启调试模式
* `target_frame` (`string`, default: "odom") - 目标坐标系
* `ekf.sigma2_q_xyz` (`double`, default: 0.05) - 状态转移噪声方差 (x,y,z)
* `ekf.sigma2_q_yaw` (`double`, default: 1.0) - 状态转移噪声方差 (yaw)
* `ekf.sigma2_q_r` (`double`, default: 80.0) - 状态转移噪声方差 (r)
* `r_xyz_factor` (`double`, default: 1.0) - 位置观测噪声方差系数 (x,y,z)
* `r_yaw_factor` (`double`, default: 1.0) - 位置观测噪声方差系数 (yaw)
* `tracker.max_match_distance` (`double`, default: 0.5) - 两帧间目标可匹配的最大距离
* `tracker.max_match_yaw_diff` (`double`, default: 0.5) - 两帧间目标同一块装甲板可匹配的最大yaw角差（大于这个值则认为装甲板发生跳变）
* `tracker.confirmation_frames`（整数，默认 4，最小 2）含首次发现的有效图像帧。仅配置旧参数时，按 `tracker.tracking_thres + 2` 换算。
* `tracker.lost_time_thres`（秒，默认 0.3）根据相邻帧间隔换算为允许连续丢失的帧数。
* `solver.prediction_delay` (`double`, default: 0.0) - 预测延迟时间（s），会影响选版
* `solver.controller_delay` (`double`, default: 0.0) - 控制延迟时间（s），不会影响选版
* `solver.max_tracking_v_yaw` (`double`, default: 60.0) - 转速大于这个值时，瞄准中心
* `solver.side_angle` (`double`, default: 15.0) - 跳转到下一装甲板的角度阈值,越大越容易切板
* `solver.gravity` (`double`, default: 9.8) - 重力加速度
* `solver.compensator_type` (`string`, default: "ideal") - 补偿器类型，可选 `ideal` / `resistance` / `ceres`
* `solver.resistance` (`double`, default: 0.001) - 空气阻力
* `solver.angle_offset_deg`（字符串数组）手动补偿表。每行按空格分隔，依次填写水平距离下限、上限，瞄准点高度下限、上限（均为 m），以及 pitch、yaw 补偿（均为度）。例如 `"0.0 6.0 -1.0 1.0 2.3 1.2"` 表示在两个开区间内向上补偿 2.3°、向左补偿 1.2°。解算器初始化时将角度转为弧度，修改配置后需重启节点。旧参数 `solver.angle_offset` 仍按弧度读取，两表同时非空时只使用度数表。

自瞄和打符解算固定使用 **23 m/s**（`qd::kFixedBulletSpeedMps`）。`/serial/receive.bullet_speed` 保留电控原始上报值，仅用于反馈有效性检查。自瞄收到首个有限且为正的弹速前不会进行弹道补偿或建议开火。

### 笔记本 Foxglove 只读诊断

车端更新代码后，先停止视觉会话，按[Jetson 部署说明](../../../docs/Jetson部署与软件验收-Lonesome-George.md#3-生成-engine-并编译)重新编译并重启主程序。新增了两种 ROS 消息，仅更新 YAML 不会出现新话题。在笔记本连接车端原有 Foxglove 桥接，导入 [solver_diagnostics.json](../../../foxglove/solver_diagnostics.json)。这个布局只订阅以下两条话题，不加载图像。

| 话题 | 发布条件 | 数据 |
| --- | --- | --- |
| `/armor_solver/solver_debug` | `debug: true` 且正在跟踪、有解算结果 | 预测和观测的距离、云台指向误差、模式、范围参数、配置延迟和解算耗时 |
| `/serial/armor_send_debug` | 步兵协议下有效距离的自瞄指令完整写入主机串口后 | 从解算开始到主机写入返回的耗时。仅收反馈、监测、打符、虚拟串口或无目标时没有此样本 |

两个发布者各自在有订阅时最高采样 10 Hz，只保留最新一条。两条消息独立采样，比较同一次解算时核对 `header.stamp`，不要按 Foxglove 收到消息的先后顺序配对。停止更新时面板可能仍显示最后一帧。

- **跟踪与模式**。`match_distance_m` 是单板预测点到最近同号观测点的距离，−1 表示没有匹配。`yaw_diff_deg` 左正，`pitch_diff_deg` 下正。`top_level` 为旋转等级，`aim_mode` 取值见下节。要看完整位置向量，可额外订阅 `/armor_solver/tracking_debug`。
- **指向误差与单侧限值**。135 mm 是整条边长，中心到边是 67.5 mm。`max_out_error` 按比例缩放这段距离，0.7 表示七成，1.8 表示 1.8 倍。当前 top0 单板模型的水平单侧限值为 47.25 mm，考虑 15° 倾角后垂直约 45.64 mm。分别对比同轴的 `*_error_mm` 和 `*_limit_mm`。这只反映云台相对期望指向的误差，跟踪匹配距离另算。
- **延迟与配置**。`configured_predict2send_ms` 是解算器读取的配置值，目前为 110 ms。`image_to_predict_ms` 是图像时间到解算开始的间隔。`solve_ms` 是单次解算调用耗时。`predict_to_send_ms` 已包含解算时间，不要再次相加。主机写入返回无法说明电控何时收到或执行指令。

### 切板诊断和异常保护

开启 `debug` 后，Foxglove 可订阅 `/armor_solver/tracking_debug`。按 `header.stamp` 与同帧的 `/armor_solver/target` 对照。断流超时的重置记录使用超时处理时刻。

* 每帧先发跟踪快照，`aim_mode=0` 表示尚未解算或没有结果。解算出结果、等级或分支变化时，以相同图像时间戳补发。按时间戳分组看最后一条，1 为单板，2 为整车直接跟随，3 为整车旋转等待。分支记录仅用于诊断。
* `events` 是可组合的标志位。0 表示无事件，1 表示面积判据触发切板，2 表示重新初始化时编号改变，4 表示等级或模型发生变化，8 表示暂时丢失，16 表示重置，32 表示匹配距离超限，64 表示状态或解算异常。常见的 17 表示切板并重置，48 表示距离超限并重置。
* `has_prediction` 为真时，可比较单板 EKF 同帧的 `predicted_position`、`predicted_velocity` 和更新后的 `position`、`velocity`。`match_distance` 是预测位置到同编号最近板的距离，单位为米。`covariance` 以行优先存储单板 EKF 的 6×6 协方差。完全丢失时位置、速度和协方差字段无效。
* 事件在当前帧的多次解算中持续生效。跟踪状态异常、发生上述事件、弹道关闭或失败、反馈无效或过期时，`/armor_solver/cmd_gimbal.fire_advice` 为假。反馈到达时间、反馈时间戳与云台 TF 时间戳使用 `solver.feedback_timeout`（默认 0.2 秒），图像沿用 `tracker.input_timeout`（默认 0.5 秒）。


## ArmorSolverNode
装甲板处理节点

订阅识别节点发布的装甲板三维位置及机器人的坐标转换信息，将装甲板三维位置变换到指定惯性系（一般是以云台中心为原点，IMU 上电时的 Yaw 朝向为 X 轴的惯性系）下，然后将装甲板目标送入跟踪器中，输出跟踪机器人在指定惯性系下的状态

订阅：
- 已识别到的装甲板 `/detector/armors`
- 机器人的坐标转换信息 `/tf` `/tf_static`

发布：
- 最终锁定的目标 `/tracker/target`

参数：
- 跟踪器参数 tracker
  - 两帧间目标可匹配的最大距离 max_match_distance
  - `DETECTING` 状态进入 `TRACKING` 状态的连续确认帧数 confirmation_frames
  - `TEMP_LOST` 状态进入 `LOST` 状态的时间阈值 lost_time_thres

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

整车模型对同编号装甲板按马氏距离关联，单板模型按三维欧氏距离和面积选择观测。

跟踪器共有四个状态：
- `DETECTING` ：短暂识别到目标，需要更多帧识别信息才能进入跟踪状态
- `TRACKING` ：跟踪器正常跟踪目标中
- `TEMP_LOST` ：跟踪器短暂丢失目标，通过卡尔曼滤波器预测目标
- `LOST` ：在装甲板模式下继续检测新图像。重新发现目标进入 `DETECTING`，连续 4 帧匹配同一编号后恢复跟踪。确认中断时回到 `LOST`，重新计数。

工作流程：

- init：

  跟踪器默认选择离相机光心最近的目标作为跟踪对象，选择目标后初始化卡尔曼滤波器，初始状态设为当前目标位置，速度设为 0

- update:

  单板模型发生面积判据切板或匹配距离超限时，会重置位置并将速度清零。单板重置和整车跟踪丢失是两个独立事件。

  稳定跟踪后首次未匹配进入 `TEMP_LOST`，继续预测并撤销开火建议。连续未匹配超过丢失阈值才进入 `LOST`。时间戳异常或 TF 查询失败时跳过该帧，暂停开火建议，等待有效观测。

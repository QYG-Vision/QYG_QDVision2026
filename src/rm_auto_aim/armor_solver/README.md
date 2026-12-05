# armor_solver

## 装甲板 V2 TinyMPC

规划器使用与同济实现一致的双积分模型、10 ms 步长和 100 点参考窗口，yaw、pitch 分轴运行 TinyMPC，并输出窗口中点的绝对角度、角速度和角加速度。目标、反馈、弹道或坐标系检查失败时输出无效参考并撤销开火建议。开火检查继续使用实际反馈与瞄准角的误差。

参数位于 `solver.mpc`，修改配置后重启节点。

## qd::ArmorSolverNode

装甲板识别节点

### 发布话题 

* `armor_solver/target` (`rm_interfaces/msg/Target`) - 整车估计的状态
* `armor_solver/ekf_update_debug` (`rm_interfaces/msg/EkfUpdateDebug`) - 每次整车 EKF 更新的先验、后验、残差、匹配板位、NIS，以及原始 PnP yaw 和优化后 yaw；双板帧可发布两条记录，后验为最终状态限幅前的值。
* `armor_solver/measurement` (`rm_interfaces/msg/Measurement`) - 本帧实际匹配的装甲板观测量，`header` 与原图时间戳及目标坐标系一致；丢检时不发布旧观测。与目标状态、串口姿态对比时应使用消息时间戳，而非接收时间。
* `armor_solver/cmd_gimbal` (`rm_interfaces/msg/GimbalCmd`) - 云台控制指令

### 订阅话题

*  `armor_detector/armors` (`rm_interfaces/msg/Armors`) - 识别到的装甲板信息

  
### 参数 

* `debug` (`bool`, default: false) - 是否开启调试模式
* `debug_ekf_update` (`bool`, default: false) - 是否发布逐次 EKF 更新诊断，仓库配置为 true，重启生效；仅成功进入整车 EKF 的观测产生记录。
* `target_frame` (`string`, default: "odom") - 目标坐标系
* `ekf.lmtd_top_model.single_armor_r_scale` (`double`, default: 4.0) - 单板帧整车 EKF 全部四维观测协方差的倍率，必须有限且不小于 1；仓库配置为 100.0，设为 1.0 可恢复基础权重，重启生效。按当前帧跟踪 ID 的观测数量判断，多板帧恢复基础噪声。
* `ekf.sigma2_q_xyz` (`double`, default: 0.05) - 状态转移噪声方差 (x,y,z)
* `ekf.sigma2_q_yaw` (`double`, default: 1.0) - 状态转移噪声方差 (yaw)
* `ekf.sigma2_q_r` (`double`, default: 80.0) - 状态转移噪声方差 (r)
* `r_xyz_factor` (`double`, default: 1.0) - 位置观测噪声方差系数 (x,y,z)
* `r_yaw_factor` (`double`, default: 1.0) - 位置观测噪声方差系数 (yaw)
* `tracker.max_match_distance` (`double`, default: 0.5) - 两帧间目标可匹配的最大距离
* `tracker.max_match_yaw_diff` (`double`, default: 0.5) - 两帧间目标同一块装甲板可匹配的最大yaw角差（大于这个值则认为装甲板发生跳变）
* `tracker.tracking_thres` (`int`, default: 2) - `DETECTING` 状态进入 `TRACKING` 状态需要连续识别到的帧数
* `tracker.lost_thres` (`double`, default: 1.0) - `TRACKING` 状态进入 `LOST` 状态需要连续丢失的时间（s）
* `solver.prediction_delay` (`double`, default: 0.0) - 预测延迟时间（s），会影响选版
* `solver.controller_delay` (`double`, default: 0.0) - 控制延迟时间（s），不会影响选版
* `solver.max_tracking_v_yaw` (`double`, default: 60.0) - 转速大于这个值时，瞄准中心
* `solver.side_angle` (`double`, default: 15.0) - 跳转到下一装甲板的角度阈值,越大越容易切板
* `solver.gravity` (`double`, default: 9.8) - 重力加速度
* `solver.compensator_type` (`string`, default: "ideal") - 补偿器类型，可选 `ideal` / `resistance` / `ceres`
* `solver.resistance` (`double`, default: 0.001) - 空气阻力

弹速直接采用 `/serial/receive.bullet_speed`，视觉不再设置弹速参数或二次滤波。收到首个有效弹速前不会进行弹道补偿或建议开火。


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
  - `DETECTING` 状态进入 `TRACKING` 状态的阈值 tracking_threshold
  - `TRACKING` 状态进入 `LOST` 状态的阈值 lost_threshold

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

## Jetson 同步范围

当前 Jetson 分支以 `old_infantry&leg_infantry-cwr&翟zc` 的 `80d093a` 为自瞄基线：
整车/平移 EKF、yaw 优化、TinyMPC 选板与轨迹规划、弹道和角度补偿、开火建议、
ROS 消息及串口 V2/V3 编解码已同步；解算参数也使用该版本的配置。

TensorRT FP16/CUDA Graph 推理、ARM64 海康 SDK、Jetson 部署配置保留。
相机内参和手眼标定已按用户要求切换为旧步兵分支的标定数据。
图像断流超过 `tracker.input_timeout`（默认 0.5 s）时继续撤销目标，
无订阅者时继续跳过调试图像绘制。这些是相对 CPU 基线保留的运行适配。
GPU 与 CPU 推理的浮点精度和处理延迟不同，实机输出不能保证逐位相同。

串口已从原 Jetson 24 字节 `0xFF` 协议同步为发送 40/接收 32 字节 `0xFE` 协议，
电控必须使用 CPU 基线对应的协议。`port_name` 保留当前 CH340 固定设备路径。
接口变更后需在 Jetson 容器内重建整个工作区：

```bash
ENABLE_TENSORRT=ON bash scripts/jetson/build.sh
source install/setup.bash
```

构建脚本默认关闭测试；需要在容器内另行打开 `BUILD_TESTING` 后运行
`rm_utils`、`armor_solver`、`armor_detector` 和 `rm_serial_driver` 的相关回归测试。
本次同步仅完成代码、参数和依赖检查；未在 Jetson 上编译或进行闭环验收。

# 步兵 Jetson 视觉工程

**更新日期 2026-12-25（北京时间）** · 分支 `infantry-jetson-Lonesome-George`

## 2026-12-25 目标重确认、切板诊断和开火建议保护

装甲板模式下，相机正常出图时，目标完全丢失后仍继续检测。重新发现同一编号的目标后，**第 4 个连续有效帧恢复跟踪**。首次发现也计为第 1 帧。确认期间漏检或编号不匹配，下一轮从头计数。整个过程无需重启 ROS，也不会主动转动云台扫描。相机取帧失败的退出逻辑保持原样。

**切板顿挫仍待实车验证。** 离线测试复现了切板重置时单板速度归零。本次保留原有速度重置、旋转等待策略和 EKF 参数，新增记录用于区分这几种情况。

### 本次功能提交

| 提交 | 改动 | 作用 |
| --- | --- | --- |
| `95469e9` | 连续四帧确认 | 初始化时清空旧计数。覆盖长时间空帧、确认中断、编号变化和重新初始化。 |
| `10efc95` | 旋转等级与状态初始化 | 限制 `top_level` 在 0～2，避免静止时降到 −1。拒绝非有限角速度，初始化单板旋转状态和云台姿态。 |
| `830cbd1` | 跟踪事件和 EKF 快照 | 新增 [TrackingDebug 消息](src/rm_interfaces/msg/TrackingDebug.msg)，记录切板、换目标、重置原因、位置、速度、匹配距离和协方差。 |
| `19d00b4` | Foxglove 跟踪话题 | 按图像时间发布诊断，标记等级或模型变化。主程序预览桥放行该话题。 |
| `b988bd1` | 跟踪与解算异常保护 | 跟踪状态或协方差出现非有限值时重置。解算异常、弹道补偿关闭或解算失败时撤销开火建议。 |
| `69b4d9e` | 过渡帧与反馈时效保护 | 非稳定跟踪、事件帧、反馈或云台 TF 过期、弹速或指令无效时，强制 `fire_advice=false`。同一图像多次解算仍受保护。 |
| `36edae9` | 无效图像保护 | 图像时间戳检查或 TF 查询失败后，禁止定时器继续沿用上一帧的开火建议，直到收到有效观测。 |
| `6bd4387` | 旋转等待诊断 | 记录生成云台指令时实际采用的单板、整车直接跟随或旋转等待分支。 |

### 参数和状态

[步兵配置](src/rm_bringup/config/node_params/armor_solver_params.yaml) 中的时间单位均为秒。

| 参数 | 当前值 | 含义 |
| --- | --- | --- |
| `tracker.confirmation_frames` | 4 帧 | 最小为 2。只有旧配置时按 `tracker.tracking_thres + 2` 换算，原值 2 对应 4 帧。 |
| `tracker.lost_time_thres` | 0.3 | 已稳定跟踪后首帧未匹配就进入 `TEMP_LOST`。按相邻图像间隔折算帧数，连续丢失超过阈值进入 `LOST`。短暂丢失期间重新匹配可直接恢复。 |
| `tracker.input_timeout` | 0.5 | 长时间没有有效图像输入，定时器撤销旧目标。 |
| `solver.feedback_timeout` | 0.2 | 同时检查串口反馈到达时间、反馈时间戳和解算使用的云台 TF 时间戳。 |

保护逻辑只能撤销 `/armor_solver/cmd_gimbal` 中的建议，不会主动发弹。串口协议、电控固件和操作手模式均未修改。

### 在 Foxglove 中排查顿挫

重新编译包含新消息的 `rm_interfaces`、`rm_utils`、`armor_solver` 和带配置的 `rm_bringup`。启用 `debug` 后，通过主程序预览桥订阅 `/armor_solver/tracking_debug` 和 `/armor_solver/target`。

1. 按 `header.stamp` 对齐图像。同一帧先发跟踪快照，后续解算更新使用相同时间戳，查看该帧最后一条。断流重置使用超时处理时刻。
2. 查看 `tracker_state`，0 为完全丢失，1 为确认中，2 为跟踪中，3 为暂时丢失。`events` 可按位组合，17 表示面积判据切板并重置，48 表示匹配距离超限并重置，4 表示等级或模型变化。
3. 当 `has_prediction=true` 时，对照同帧预测和更新后的 XYZ 位置、速度。再看 `aim_mode`，0 为尚无解算结果，1 为单板，2 为整车直接跟随，3 为旋转等待。其余事件位和协方差顺序见[解算器说明](src/rm_auto_aim/armor_solver/README.md)和[消息定义](src/rm_interfaces/msg/TrackingDebug.msg)。

### 本次离线验证

在断网的 x86_64 容器中使用 ROS 2 Humble 构建上述 4 个包。临时工作区使用匹配架构的海康 SDK，仓库的 Jetson 架构检查未改动。

- 9 组共 57 个测试通过，包括 `armor_solver` 24 个、`rm_utils` 30 个、`rm_bringup` 3 个。
- 启动解算节点，确认安装配置中的确认帧数为 4，反馈超时为 0.2 秒。单独传入旧参数 3 时，确认帧数为 5。
- 核对了新消息类型、发布端和预览桥白名单。仅主程序预览桥放行跟踪话题。未连接实车或 Foxglove 客户端，尚未测量切板时的云台响应。

## 2026-12-24 相机与姿态时间对齐

代码移植和离线回归已完成。**尚未实车测量，两个时间偏移都保留为 0 秒。**
下一步先核对 6 mm 相机内参、手眼外参和实际采集设置，再做动态标定及独立验证。
离线测试中的 ±10 ms 是人为注入的测试量，不能当作步兵标定值。

### 已完成

| 模块 | 改动和提交 |
| --- | --- |
| 图像观测 | `b5405ac` 参考 HERO 和哨兵，YawPnP 的云台和相机 TF 都按图像时间查询。TF 缺失时跳过本帧，避免零时间戳或非正时间间隔进入跟踪更新。 |
| 海康相机 | `668858c`、`195ac5c` 使用 SDK 主机时间戳减半曝光估算曝光中点。过滤无效时间戳，归还 SDK 缓冲区，备用采集路径也保留原图像时刻。 |
| MCU 同步 | `6fd26c7` 沿用 HERO 时钟同步器，补充计数回绕、乱序、重启及异常跳变保护。补偿只在发布反馈和 TF 时加一次，两者时间戳一致。 |
| 步兵协议 | `f2d1c0a` 按电控侧提供的 Fight 模式说明更新[协议文档](docs/infantry-jeson串口协议_电控对接.md)。保留 24 字节大端帧、帧头 `0xA5`、帧尾 `0x5A`、弧度和 921600 波特率。 |
| 标定子模块 | `947359f` 指向 `d5c2d38`。子仓库的 `655df15` 统一曝光中点，`5316d1a` 共用时钟映射和姿态插值，`8d7741d` 增加动态求解，`d5c2d38` 增加工作台独立验证和确认写回。 |
| 离线回归 | `400f056` 新增[无设备测试脚本](scripts/test_timing_offline.sh)，同时检查标定仓库独立构建所用的同步器副本与主工程一致。 |

### 两条时间轴如何匹配

按电控侧说明，云台板本地 BMI088 的 roll、pitch、yaw 来自同一次姿态解算。
`mcu_timestamp` 是**解算完成后的姿态发布时间**（uint32 毫秒，偏移 18～21）。
传感器原始采样、解算发布和 USB 发包是不同事件。yaw 无额外 CAN 链路，三轴共用一个时间戳。
动态标定估计当前采集链路的固定时间差，可能包含采样至解算发布的延迟，无法单独分离各段延迟。

| 位置 | 计算方式 | 当前值 |
| --- | --- | --- |
| 主工程与标定相机 | 图像时刻 = SDK 主机时间戳（ms）减半曝光（µs，先换算到同一单位） | 标定端再映射到单调时钟 |
| [标定配置](QYG-open-cv-calibration/config/calibration.yaml) | 姿态查询时刻 = 图像时刻 + `Serial.timeshift_cam_imu` | `0.0` 秒 |
| [ROS 串口配置](src/rm_bringup/config/node_params/serial_driver_params.yaml) | 反馈和 TF 时间 = MCU 映射时刻 + `timestamp_offset` | `0.000` 秒 |

同步器展开正常回绕，孤立倒退包丢弃，连续三包倒退时重建基准。零计数或异常偏差时，
ROS 使用接收时间并限频告警。启用 MCU 时间的标定程序跳过回退样本。
`max_timestamp_age: 0.200` 是 ROS 保护阈值（秒），不能用作补偿值。
本次没有修改 EKF 参数、运动预测延迟或电控固件。

## 无车测试与结果

在仓库根目录执行下列命令即可复测时间对齐核心逻辑。需要 Linux、C++17、pkg-config、
OpenCV 4、Eigen3、yaml-cpp、fmt 和 GoogleTest。无需 ROS、海康 SDK、相机或真实串口。

```bash
bash scripts/test_timing_offline.sh
```

| 2026-12-24 验证环境 | 实际结果 |
| --- | --- |
| 本机 x86_64 离线脚本 | 34/34 通过。覆盖协议、伪串口、时钟、姿态插值、曝光中点及动态偏移。 |
| ROS 2 Humble 隔离容器 | `rm_interfaces`、`rm_utils`、`hik_camera`、`armor_solver`、`rm_serial_driver` 编译通过。工具库、解算、串口共 12/12 个测试目标通过。 |
| 标定子仓库 | 六个程序编译通过，CTest 102/102 通过。合成 7×7 圆点板经检测、PnP 和姿态插值后恢复 −10、0、+10 ms。换节奏验证后，反向补偿与无改善的候选均未通过写回判定。 |
| 工作台 | 内嵌 JavaScript 语法检查通过。离线图片模式下，两个动态任务均提示接入实时相机，配置保持不变。 |

以上各组有重叠。完整编译及 CTest 使用临时源码副本和标定仓库 `1795c12` 中的 x86_64 SDK，
仅在该副本中替换了 SDK 架构选择。正式工程仍限定 Jetson ARM64。
尚未验证 Jetson 原生构建、相机实际曝光时刻、固件计数、串口抖动或实车补偿效果。

## 上车后按顺序完成

### 1. 核对设备和已有标定

- [ ] 在 Jetson 上构建主工程，确认使用 `RM_VISION_PROFILE=jetson`。参考[构建脚本](scripts/jetson/build.sh)和[上车调试流程](docs/自瞄上车调试流程-Lonesome-George.md)。
- [ ] 核对当前 6 mm 相机和分辨率。[ROS 内参](src/rm_bringup/config/camera_info.yaml)的 fx 约为 1855.28，[标定配置](QYG-open-cv-calibration/config/calibration.yaml)的 fx 约为 1843.04。两份参数不同，已原样保留。按实际相机验证矩阵和畸变，统一采用同一套有效结果。
- [ ] 本次检出没有 `handeye_calibration.yaml`。将该车对应的有效文件放在标定程序启动目录，或完成手眼标定。验证固定板位置稳定，并核对[主工程外参](src/rm_bringup/config/launch_params.yaml)中的 `gimbal2camera`。
- [ ] 对照[通用相机配置](src/rm_bringup/config/node_params/camera_driver_params.yaml)和[Jetson 覆盖项](src/rm_bringup/config/jetson/camera_driver_params.yaml)，核实相机实际生效值。标定默认已对齐 6 mm 配置，目标帧率 160 Hz、曝光 5000 µs、增益 16.9、双轴翻转、ADC 沿用设备设置。调整后重启工作台。
- [ ] 核对 Jetson 串口路径和 921600 波特率，确认 Fight 模式下计数随姿态更新，单位为 ms。持续出现回退、缺样或时间跳变时，先排查数据源。

### 2. 启动标定工作台

停止占用相机或串口的程序。固定底座和标定板，仅做云台摆动，关闭发射功能。
从仓库根目录进入子模块构建并启动，保持工作目录与手眼文件所在目录一致。

```bash
cd QYG-open-cv-calibration
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j2
./build/calibrationWorkbench --config-path=config/calibration.yaml
```

打开 [工作台](http://localhost:8080)，使用海康相机和 MCU 姿态发布时间。
详细流程见[标定仓库说明](QYG-open-cv-calibration/README.md)。

### 3. 动态标定和独立验证

1. 选择“动态时间偏移标定”。左右各摆约 5°，平滑换向，采集 6～10 秒，保持整板清晰可见。
2. 最近 12 秒至少有 30 个有效帧、4 秒跨度、6° 总摆幅和 3 次换向后，点击“计算时间偏移”。搜索范围 ±60 ms，步长 1 ms。
3. 在同一工作台会话选择“开始独立验证”，换节奏重新采集，点击“对比补偿效果”。角度 RMSE 相比原配置降低超过 5% 且不高于零偏移时才允许确认写回。
4. 建议重复三轮，记录零偏移、原配置和候选偏移的 RMSE。每轮另存启动目录中的 `timeshift_calibration.yaml` 和 `timeshift_validation.yaml`，下一轮会覆盖同名报告。结果不稳定时保留原值。

### 4. 写入 ROS 并复核

工作台确认只修改标定仓库。采集条件和时间基准一致且验证通过后，将
**`timestamp_offset = -Serial.timeshift_cam_imu`** 写入 ROS 串口 YAML。两个配置都用秒，网页显示毫秒。
确保部署的配置已更新，重启 ROS 后用 `ros2 param get /serial_driver timestamp_offset` 核实。

分别做静止、左右往复和不同角速度的固定板观测，比较零补偿与新值下的世界坐标波动、
TF 查询失败及时间回退情况。若补偿后变差，恢复原配置并检查内外参和两端时间基准。
最终记录实测日期、车辆、相机、固件版本、曝光、帧率、偏移与验证误差。

## 版本交接

主工程和标定子模块各有独立 Git 历史。跨机器部署前先发布标定子仓库的提交，
再发布引用它的主工程提交。新机器检出主工程后使用 `git submodule update --init --recursive` 获取对应版本。

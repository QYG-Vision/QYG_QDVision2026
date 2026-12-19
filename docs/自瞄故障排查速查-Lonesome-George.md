# 自瞄故障排查速查 - Lonesome George

更新日期：2026-11-19。适用当前仓库、ROS 2 Humble、Jetson GPU 容器，默认无命名空间。

本文按现象定位问题，不是另一套上车流程。首次接硬件按 [自瞄上车验收流程](自瞄上车验收流程-Lonesome-George.md)执行；GPU 环境和 engine 问题看 [部署与软件验收](Jetson部署与软件验收-Lonesome-George.md)，本机版本见 [环境总览](Jetson当前环境总览-Lonesome-George.md)。排查真实电控前先禁用自动跟随和发射，不要向云台话题随意发布测试指令。

## 1. 先确认环境和实际配置

宿主机用 `rv` 或 `docker exec -it rv_devel_ bash` 进入容器。每个新容器终端执行：

```bash
cd /ros_ws
source /opt/ros/humble/setup.bash
source /opt/openvino/setupvars.sh
source install/setup.bash
export ROS_DOMAIN_ID=0
export RM_VISION_PROFILE=jetson
export RM_VISION_INFERENCE_BACKEND=tensorrt
```

先启动主程序，再在另一个同环境终端查询；`docker compose up -d` 只启动开发容器，不会自动启动自瞄。

```bash
ros2 node list
ros2 param get /armor_detector yolo.backend
ros2 param get /armor_detector yolo.model
```

| 容易弄错的地方 | 当前规则 |
| --- | --- |
| 改了通用开关却没生效 | Jetson 的视频、虚拟串口和桥接开关以 `config/jetson/launch_params.yaml` 覆盖项为准 |
| GPU 构建/运行 | 三文件 Compose；构建显式 `ENABLE_TENSORRT=ON bash scripts/jetson/build.sh` |
| 换了代码但表现没变 | 停旧程序，重新构建、source、重启；Git 提交不会更新运行进程 |
| 修改配置或内参 | 重建 `rm_bringup`、source、重启；在线参数通常不会自动写回文件 |
| 查不到节点或话题 | 先查程序是否退出、终端是否在同一 `ROS_DOMAIN_ID`；命名空间非空时调整下文路径 |

## 2. 没有图像、颜色不对或帧率低

```bash
ros2 topic hz /image_raw
ros2 topic echo /camera_info --once --qos-reliability best_effort
ros2 param get /camera_driver camera_6mm.acquisition_frame_rate
```

- 先确认使用话题相机模式：`video_player: false`、`use_state_machine_camera: false`、`replay: false`。视频和状态机模式没有 `/camera_driver`；状态机模式通常没有 `/image_raw`。
- 查相机 USB 连接、供电、线缆和 SDK 日志；用 `lsusb -t` 查看协商链路速率，不能只凭输出帧率判断 USB2/USB3。
- 单相机可关闭序列号选择；多相机必须配置真实序列号。确保没有独立预览和主程序抢同一个设备。
- Jetson 的通用覆盖文件为 `config/jetson/camera_driver_params.yaml`。当前 6 mm 请求 160 Hz，8 mm 请求 30 Hz。独立采集使用下节的专用配置。请求值与实测帧率可能不同。
- 颜色异常先查实际像素格式与 Bayer 排列；模糊先查对焦、运动拖影和曝光。镜头按工作距离调好后固定，不要套用“焦距/光圈拧到最大”。改变光学设置或工作分辨率后重新核对标定。
- `/camera_info` 必须对应实际尺寸和镜头；有消息不代表内参正确。

独立话题相机节点只支持当前相机的曝光、增益在线调整，使用浮点数：

```bash
ros2 param set /camera_driver camera_6mm.exposure_time 1000.0
ros2 param set /camera_driver camera_6mm.gain 16.9
```

其他采集参数改 YAML 后重启；软件接受参数也不保证设备接受该数值，检查 SDK 日志与画面。

## 3. Foxglove 连不上或看不到结果图

### 另一台电脑看预览

当前 Jetson 的 Wi-Fi 地址是 `192.168.3.133`，按 NoMachine 当前客户端地址暂定查看电脑为 `192.168.3.99`。在这台电脑本地打开 Foxglove，选择 Foxglove WebSocket，填写 `ws://192.168.3.133:8765`。用一个 Image 面板选择 `/camera_preview/compressed`，也可以导入 [单画面布局](../foxglove/jetson_camera_preview.json)。确认看到连续画面后，可断开 NoMachine 会话，减少桌面编码负载。

- [Jetson 配置](../src/rm_bringup/config/jetson/launch_params.yaml) 的 `preview_lan_address` 填 Jetson 地址，`preview_lan_viewer` 填查看电脑的 IPv4。当前入口限定同一私有 /24 网段。地址变更后修改并重启预览，查看地址设为 `""` 即关闭局域网入口。使用可信局域网，普通 WebSocket 没有加密，来源地址限制不能替代用户认证。
- 只有预览程序运行时才会监听。Jetson 上用 `ss -ltn 'sport = :8765'` 核对本机和局域网两个地址。只出现本机时，检查 Wi-Fi 地址是否变化及启动日志。远端地址不匹配时 TCP 可能先建立再关闭，要以 WebSocket 和实际收图为准。若电脑开启了系统代理，让局域网地址直连。
- 局域网转发仅连接本机只读桥接。Jetson 上无需启动 Foxglove 桌面版。两个入口不能同时占用相机或端口。独立预览与主程序的预览共用 `preview_jpeg_quality: 70`。
- 2026-12-19 实机的本机转发测试中，独立采集在 JPEG 质量从 80 调到 70 后，平均每帧由 57.8 KB 降到 45.0 KB，接收约 60 Hz。只加载主程序的相机、预览及桥接组件，约 59.87 Hz，图像时间戳至接收的中位数为 19.1 ms、95 分位为 30.1 ms。结果未包含 Wi-Fi、客户端显示或完整主程序负载。

### 独立采集与预览（2026-12-19 实测）

当前独立预览请求 160 Hz，曝光 5000 µs，增益 23.9 dB。相机 MV-CS020-10UC 在 1624 × 1240 下回读的 `AcquisitionFrameRate` 为 160 Hz，`ResultingFrameRate` 为 90.001 Hz。本机 ROS 订阅采样 6 秒，CameraInfo 和 JPEG 各收到 540 帧，分别为 89.92 Hz 和 89.94 Hz。不订阅 JPEG 时 CameraInfo 为 89.94 Hz。测试未包含网络传输和客户端显示。

此前室内预览使用 15000 µs 曝光、23.9 dB 增益、60 Hz 请求帧率及驱动端 180° 翻转，JPEG 质量为 70。SDK 回读曝光 15000 µs、增益 23.909401 dB。5 秒订阅采样，CameraInfo 59.97 Hz，JPEG 59.98 Hz，各收到 300 帧。预览组件自身未再次翻转，也未额外限制帧率。

退出占用相机的程序，在容器里启动独立采集。Foxglove 连接 `ws://127.0.0.1:8765`，Image 面板选择 **`/camera_preview/compressed`**。

```bash
source /opt/ros/humble/setup.bash
source /ros_ws/install/setup.bash
ros2 launch rm_bringup camera_preview.launch.py with_camera:=true
```

- 专用配置在 `src/rm_bringup/config/jetson/camera_preview_params.yaml`。修改文件后重启独立采集。若室内画面偏暗，可在上述启动命令末尾追加 `exposure_us:=15000.0 frame_rate:=60.0` 临时使用此前的设置。
- 两个镜头的 `ReverseXY` 都设为 `true`。已实测 6 mm 的 X、Y 反转成功。ROS 原图 `/image_raw`（1624 × 1240）和预览（812 × 620）均旋转 180°。保存原图请使用 ROS 原图话题。标定参数未变，使用旧标定前需核对方向。
- 在此次室内光照下，5 ms、16.9 dB 时约 65% 像素的灰度低于 10/255。23.9 dB 时，15 ms 和 30 ms 的灰度 ≥250 占比分别约为 0.08% 和 11%。60 Hz 的帧周期约 16.7 ms，光线不足时建议补光。增益过高会增加噪声，曝光过长会使运动画面拖影。
- 同为 60 Hz 采集，跨进程 ROS 订阅原图实测 41.83 Hz，最长间隔 84.5 ms。进程内缩图后按需编码 JPEG，订阅实测 59.96 Hz，最长间隔 24.1 ms。两次各测 6 秒，未测客户端渲染帧率。原图跨进程保存仍有传输开销。

### Jetson 主程序的 Foxglove 显示

Jetson 主程序开启桥接后，远端按上节连接，本机可以使用 `ws://127.0.0.1:8765`。将原先选中 `/image_raw` 的 Image 面板改为 **`/camera_preview/compressed`**。无需再启动独立相机或第二个桥接。旧布局可能在断线后继续显示最后一帧，可对照连接状态和画面时间。

- 2026-12-19 11:23:22，内核日志确认系统内存耗尽并终止了正在桥接原图的 `foxglove_bridge`。当时桥接进程匿名驻留内存约 2.76 GiB。出现退出码 -9 时可通过 `journalctl -k --since "10 min ago" | grep -Ei 'out of memory|killed process'` 核实原因。
- `src/rm_bringup/config/jetson/launch_params.yaml` 中的 `preview_rotate_180: true` 只旋转显示副本，`preview_max_fps: 60` 只限制预览帧率。ROS 原图、曝光和标定不变。若以后在驱动端启用翻转，需关闭显示端翻转，避免重复旋转。
- 两种入口仅桥接 JPEG 预览、`/camera_info` 和 `/camera_driver/heartbeat`。手动使用 `with_camera:=false` 只启动桥接，需要已有组件发布 JPEG。独立采集时由相机端翻转，预览组件不再旋转。
- 此前在 45 Hz 配置下，用非对称测试图验证了 180° 旋转。单独加载主程序的相机、预览组件和桥接，实机测试 20 秒，WebSocket 端收到 45.02 Hz，平均每帧约 32 KB，桥接进程各次采样的驻留内存约 38 MiB。未测完整程序负载或桌面渲染帧率。

### 其他环境下的通用桥接（不适用于上述本机预览桥）

`config/jetson/launch_params.yaml` 中 `foxglove_bridge: false` 时，在已准备好环境的容器终端手动运行：

```bash
ros2 run foxglove_bridge foxglove_bridge --ros-args -p port:=8765
```

若开关为 `true`，主程序自动启动桥接，不要再运行第二个。客户端连接本机 `ws://localhost:8765`，外部电脑用 `ws://车载电脑IP:8765`，并检查网络和端口访问。

```bash
ros2 node list
ros2 param get /foxglove_bridge port
ros2 topic info /armor_solver/result_img/compressed --verbose
```

- 看图选择 **Image** 面板：原图 `/image_raw`，结果图 `/armor_solver/result_img/compressed`；3D 面板用于 TF 和 Marker。
- 检测器的 Jetson `debug` 当前为 `false`。需要结果图时同时核对检测器、解算器的 `debug`，修改配置后重启。
- 没有图像订阅者时，当前解算器会跳过结果绘图；没有面板订阅时，Foxglove 的 `Hz` 显示 `--` 不代表程序没运行。
- 桥接没有 `/foxglove_bridge/heartbeat`。传统检测的二值图、数字图不适用于当前 YOLO 路线。

## 4. 有图但不识别、不跟踪或目标位置不对

```bash
ros2 topic echo /serial/receive --once --qos-reliability best_effort
ros2 topic echo /armor_solver/armors --once --qos-reliability best_effort
ros2 topic echo /armor_solver/target --once --qos-reliability best_effort
ros2 topic echo /armor_solver/cmd_gimbal --once --qos-reliability best_effort
```

- 模式 `0` 识别红板，`1` 识别蓝板。虚拟模式用 `ros2 param set /virtual_serial vision_mode 0` 切换；真实模式核对电控下发的 `/serial/receive.mode`。不要只改检测器颜色，串口会持续同步模式。
- `/armor_detector/armors` 是调试输出，受检测器 `debug` 控制；优先看 `/armor_solver/armors` 和 `/armor_solver/target`。
- 看日志是否提示 `camera_info is not ready`、TF 外推或持续变换失败。核对图像时间、姿态时间和坐标系，不要直接改成当前时间掩盖时差。
- 距离不对先查工作分辨率、内参、装甲板尺寸；目标随云台转动漂移先查姿态方向、时间对齐和外参。不要先用 `angle_offset` 大幅补偿。

## 5. 真实串口没有数据或方向不对

> 2026-12-18 更新　当前 Jetson 配置仅监测指定的 STM32 设备，不发布串口反馈或姿态 TF。以下旧版双向串口检查不适用于监测模式。详见[修复总结](Jetson故障修复总结-20261218.md)。

先停主程序，将 Jetson 覆盖的 `virtual_serial` 设为 `false`；核对 `config/node_params/serial_driver_params.yaml`。当前端口为 `/dev/ttyUSB0`，波特率为 `921600`，必须与实际设备和电控一致。

```bash
ls -l /dev/ttyUSB0
lsusb
ros2 topic hz /serial/receive
ros2 topic echo /serial/receive --qos-reliability best_effort
```

- `/dev/rm_usb0` 只有配置了对应 udev 规则才存在，不是必备路径；使用别名时同步修改 `port_name`。
- 无话题输出可能是端口、权限、波特率、帧格式或解析错误，不能直接断定电控没发送。必要时在串口 YAML 中启用 `enable_data_print` 后重启，检查原始数据。
- 当前主启动在 `rune: false` 时强制用 `hero` 实现。按 [电控协议](infantry-jeson串口协议_电控对接.md)核对 **24 字节单帧、float32 大端序、角度 rad、弹速 m/s**。
- 禁用跟随，手动转云台：yaw 向左为正，pitch 向下为正。确认反馈与控制目标采用一致参考系；有数据不等于单位和协议正确。

## 6. 断流后仍有指令、相机掉线或程序退出

- `/armor_solver/cmd_gimbal` 是定时发布，目标失效后仍有消息是正常的。看内容是否为 `id="0"`、`distance=-1`、`fire_advice=false`，以及目标 `tracking=false`，不要只看频率。
- `tracker.input_timeout` 当前为 0.5 秒，从最后一次有效处理结果开始计时；超时后清空旧跟踪。恢复输入后需重新确认目标。
- 当前独立相机节点连续取帧失败超过 5 次会调用 ROS shutdown，组合主程序可能整体退出；没有保证 USB 拔插后自动恢复。先恢复设备、确认旧程序退出，再重新启动。
- 程序已退出就不会再发送无效指令，电控必须有自己的视觉失联/串口超时保护。
- `scripts/jetson/check_stream_recovery.py` 只用于视频加虚拟电控的软件测试，不在真实硬件联调时运行。

## 7. GPU、延迟和跟随异常

- `yolo.backend` 应为 `tensorrt`，`yolo.model` 应指向本机 FP16 engine；不是把 OpenVINO 的 `device` 改成 `GPU`。
- engine 缺失、换机或 TensorRT/CUDA 环境变化，按部署与软件验收文档重新生成。CUDA Graph 是否启用看日志 `CUDA graph enabled`；捕获失败回退普通 TensorRT，不等于回退 CPU。
- CPU 对照：停主程序，在准备好环境的 GPU 容器终端设置 `export RM_VISION_INFERENCE_BACKEND=openvino` 后重启主 launch。恢复 GPU 时设置为 `tensorrt`；不必为一次对照重编译或重建容器。
- `/image_raw` 是采集率，`/armor_solver/target` 是结果输出率，云台指令率是定时器频率，三者不能混为模型 FPS。心跳也不是通用吞吐指标。
- 记录原图时间到结果的延迟、长间隔和 CPU/内存负载；多个图像订阅器会增加开销，比较时保持观测条件一致。性能脚本见部署与软件验收文档。
- 当前 `solver.predict2send_delay=0.11` 需要在真实 GPU 链路上重新测量；先查成像、标定、姿态和时间，再调预测与弹道，每次只改一类参数。

## 8. 保留哪些证据

保存提交号、启动环境、实际参数、完整报错、异常时间和录包。按 [验收流程第 8 节](自瞄上车验收流程-Lonesome-George.md#8-记录与收尾)记录原图、内参、姿态、TF、目标与指令。

当前仓库不提供旧笔记中的 `zero_order_gimbal_test` launch、`set_gimbal_target` 可执行程序或 `calculateError` 工具，不再把它们作为排查步骤。需要固定角度控制测试时，先与电控另行确认工具、单位和安全条件。

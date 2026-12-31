# Jetson 自瞄启动器

在宿主机仓库根目录，以桌面普通用户执行以下命令。先按[部署与软件验收](../../../docs/Jetson部署与软件验收-Lonesome-George.md)准备好 `rv_devel_`，确认当前用户可使用 Docker、`/ros_ws` 挂载当前仓库、工作区已编译。开机后台和登录桌面两种方式选一种，不要同时启用旧看门狗。

## 上电后台启动

安装器会启用当前用户的 linger 和 `qyg-vision.service`，关闭 GNOME 登录自启。系统停在登录界面时服务也能运行，无需保存密码。运行安装命令只配置下次开机，第二条命令可立即启动。

```bash
bash src/rm_upstart/vision_desktop/install_desktop_entries.sh --boot
systemctl --user start qyg-vision.service
```

服务在 Docker 就绪后，持续等待[车端配置](../../rm_bringup/config/jetson/launch_params.yaml)指定的 Echo 串口和海康 USB 相机。等待没有超时，期间不会启动 ROS、采集图像或运行虚拟串口。相机和串口都出现后自动启动一次，无需重启服务。只认配置中的固定设备路径，普通 USB 串口不会触发启动。开机服务要求 `virtual_serial` 和 `replay` 均为 `false`。

启动条件是系统识别出设备节点。接线前请确认设备允许实车运行。驱动打开串口后才能验证反馈数据。当前实车配置启用双向通信，`/serial/receive` 传递电控反馈的当前姿态，`/armor_solver/cmd_gimbal` 传递视觉计算的目标角度。程序运行中断线后的处理由串口驱动负责。

双击 **启动自瞄** 会启动服务或显示当前会话的日志，关闭日志窗口不影响后台程序。双击 **停止自瞄** 或执行 `systemctl --user stop qyg-vision.service` 可以取消等待或停止本次运行。用以下命令检查本次启动。

```bash
systemctl --user status qyg-vision.service --no-pager
run_id=$(systemctl --user show qyg-vision.service -p InvocationID --value)
journalctl -b "_SYSTEMD_INVOCATION_ID=$run_id" -o cat --no-pager | grep -E '启动器|Loaded node'
```

服务等待设备时也会显示 `active`。日志中的“正在等待串口”表示视觉程序尚未启动，`Loaded node '/serial_driver'` 表示已加载物理串口节点。预览进程会单独等待本机局域网地址，不阻塞相机。手动停止后，接入串口不会触发启动，直到再次启动服务或重新上电。

## 登录桌面后启动

只在登录 Ubuntu GNOME 后打开“自瞄调参”终端。若已启用开机服务，先执行 `systemctl --user disable --now qyg-vision.service`。在桌面模式下，按 **Ctrl+C**、关闭终端或双击 **停止自瞄** 都会停止本次会话，容器保持运行。

```bash
cd src/rm_upstart/vision_desktop
./run_vision_session.sh --check
./install_desktop_entries.sh --enable
```

检查模式要求容器已在运行。它会检查容器、工作区、ROS 入口和已配置的串口路径，不打开串口、不启动 ROS 节点，也不会测试相机出图。没有接入已配置的电控时，`--check` 立即报告缺少设备，桌面前台启动等待 30 秒，开机服务持续等待。

安装器会创建三个入口。首次安装不带参数时，默认保留手动启动。再次安装不带参数时，保留已有开关状态。

| 入口 | 作用 |
| --- | --- |
| `~/.config/autostart/qyg-vision-autostart.desktop` | 随当前用户登录打开终端 |
| 桌面上的 `启动自瞄.desktop` | 手动启动并查看实时日志 |
| 桌面上的 `停止自瞄.desktop` | 请求停止当前启动器管理的程序 |

桌面目录由 `xdg-user-dir DESKTOP` 确定。若桌面仍将快捷方式显示为文本文件，右键选择“允许启动”。入口引用当前仓库的绝对路径。移动仓库或切换到不含这些脚本的分支前，先停止并卸载入口。

## 开关和卸载

以下命令均在 `src/rm_upstart/vision_desktop` 目录执行。

```bash
./open_vision_terminal.sh                # 打开自瞄终端
./stop_vision.sh                         # 停止本次会话
./install_desktop_entries.sh --disable  # 取消开机和登录自启，保留当前会话及桌面快捷方式
./install_desktop_entries.sh --enable   # 恢复登录自启
./uninstall_desktop_entries.sh          # 停止并移除开机服务，删除三个入口
```

卸载前先停止正在运行的桌面会话。手动在其他终端启动的程序需要在原终端停止。卸载保留用户的 linger 设置，避免影响其他用户服务。若确认其他服务不需要开机运行，可以执行 `loginctl disable-linger`。

## 运行与排查

- 仅查看 Foxglove 实车数据时，在此目录运行 `./run_vision_session.sh --feedback-only`。本次会话通过监测端口接收反馈和发布 TF，串口驱动不订阅云台指令。Foxglove 仍能显示解算器计算的指令。已有的严格监测配置优先，仍不发布反馈。普通桌面快捷方式沿用原配置。
- 如果主组件容器崩溃，启动器会关闭桥接并保留退出码。可查看 `~/.ros/log/` 对应时间目录下的 `launch.log`。只重连 Foxglove 不能恢复已退出的发布节点。
- 启动器等待 Docker 就绪，最长约 60 秒。它检查容器挂载和 `RM_VISION_PROFILE=jetson`，复用已存在的容器。容器已停止时会先启动它。不会重建容器、切换镜像或重新编译。
- 容器内加载 ROS 2 Humble 和 `/ros_ws/install/setup.bash`，按安装目录里的 Jetson 配置检查串口。桌面前台模式最多等待 30 秒。超时后检查连接、`/dev/serial/by-id/` 和配置中的设备名，确认后双击 **启动自瞄**。
- 启动命令为 `ros2 launch rm_bringup bringup_SingleProcess.launch.py`。相机、串口模式、推理后端和 Foxglove 沿用现有设置。终端错误会保留到按 Enter。
- 若提示已有视觉服务，请检查 `systemctl is-active rm.service rm_vision.service` 和 `docker top rv_devel_`。启动器不会主动停止其他程序。
- 宿主机和容器各自使用独占锁。停止请求经 `$XDG_RUNTIME_DIR/qyg-vision/stop.sock` 发送。连接断开或宿主心跳中断 10 秒后，容器只清理本次 launch 进程组。这里的心跳用于检测桌面会话存活，不检查 ROS 话题。
- 离线测试可在本目录运行 `python3 -B -m unittest discover -s tests -v`。

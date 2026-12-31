# rm_upstart

## Jetson 开机和桌面启动器

[安装、开关与故障排查](vision_desktop/README.md)。用 `--boot` 安装后，`qyg-vision.service` 随系统启动，不需要登录桌面。服务持续等待指定的真实串口和海康 USB 相机，两者就绪后自动启动视觉程序。用 `--enable` 安装的桌面模式只在登录 GNOME 后启动。

## 旧版看门狗

`rm_watch_dog.sh` 通过 `ros2 topic echo` 检查节点的 heartbeat 话题。话题缺失或等待 10 秒没有收到数据时，脚本尝试重启 ROS。旧版 `register_service.sh` 将它注册为宿主机的 `rm.service`。

旧脚本会执行 `pkill -f ros`，可能影响其他 ROS 进程。桌面启动器不调用这些脚本，请勿同时启用两种方式。

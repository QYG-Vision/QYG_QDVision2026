# 轮腿可选桌面启动器

适用于 Ubuntu GNOME、Docker Compose 和已构建的 /ros_ws。保留现有 vision 命令与自启方式。
若改用桌面入口，先确认没有其他自启任务同时拉起视觉。安装会同时创建登录自启和桌面启动、停止入口。

在仓库根目录运行 bash src/rm_upstart/vision_desktop/install_desktop_entries.sh 安装。
停止本启动器管理的会话后，运行 bash src/rm_upstart/vision_desktop/uninstall_desktop_entries.sh 卸载。

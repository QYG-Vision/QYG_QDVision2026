# 自瞄调参桌面启动器

## 本机部署状态

本机为 Ubuntu 22.04.5、GNOME、gnome-terminal，已配置图形自动登录。
仓库 `/home/robomaster/QD_Vision26`；Compose 服务 `rv_devel`，容器 `rv_devel_`，
挂载工作空间 `/ros_ws`。Docker 开机启用，当前用户可直接使用 Docker。
容器由当前仓库创建，另外带有原有 IPC/X11 override；本功能不重建现有容器。

用户随后已授权切换新方案。旧 `rm_vision.service` 已停止并禁用，
`~/.config/autostart/rm_vision.desktop`、`autostart.sh.desktop` 已设为隐藏并禁用。
已核实工作目录和命令后，停止旧登录脚本和残留 screen 看门狗进程组。
新登录入口为 `Hidden=false`，桌面启动器已运行真实自瞄。
旧配置备份在 `~/.local/state/qyg-vision-backups/20261211-214731/`。

## 安装和卸载

在仓库根目录执行（无需 sudo）：

```bash
bash src/rm_upstart/vision_desktop/install_desktop_entries.sh
bash src/rm_upstart/vision_desktop/uninstall_desktop_entries.sh
```

入口位置：

- `~/.config/autostart/qyg-vision-autostart.desktop`
- `$(xdg-user-dir DESKTOP)/启动自瞄.desktop`
- `$(xdg-user-dir DESKTOP)/停止自瞄.desktop`

本机桌面目录为 `/home/robomaster/Desktop`。GNOME 首次打开桌面快捷方式可能需要右键
选择“允许启动”。安装器拒绝覆盖未知同名文件；卸载器只删除带标记的三个入口。
卸载前先停止由本启动器管理的会话。仓库脚本可以保留，不影响旧方案。

## 启动、停止和调参

双击“启动自瞄”，或在仓库根目录执行：

```bash
src/rm_upstart/vision_desktop/open_vision_terminal.sh
src/rm_upstart/vision_desktop/stop_vision.sh
```

终端中 Ctrl+C、关闭终端或双击“停止自瞄”都请求清理本次启动。
停止命令不会停止旧服务，也不会停止容器或其他程序。修改
`src/rm_bringup/config/launch_params.yaml` 或对应节点参数后，先停止再启动。
容器显式加载 `/opt/ros/humble/setup.bash`、`/ros_ws/install/setup.bash`，执行：

```bash
ros2 launch rm_bringup bringup_SingleProcess.launch.py
```

当前实物相机、物理串口、装甲板自瞄、Foxglove 配置保持原样。
不调用视觉看门狗，不自动重启 launch，不自动编译工作空间。

## 进程归属、日志和故障

宿主端使用 `$XDG_RUNTIME_DIR/qyg-vision/session.lock` 的 flock 和 `stop.sock`。
停止入口通过当前会话独占的 Unix socket 请求停止，不按 PID 名称杀进程。
容器内 `/tmp/qyg-vision-session.lock` 提供第二层独占锁。
锁文件本身可以保留，进程退出后内核释放锁；下次启动重建陈旧 socket。

容器监督程序将 launch 放入独立会话和进程组。宿主发送心跳；停止请求、EOF 或
10 秒心跳超时触发 SIGINT，8 秒后升级 SIGTERM，再等 4 秒后升级 SIGKILL。
只作用于本次创建的组。正常 ROS launch 派生进程会继承该组；自行 setsid 的外部程序
不在此保证范围内。终端输出直接展示日志；ROS 日志位于容器 `/root/.ros/log`，
本机绑定到 `~/.ros/log`。不另存宿主终端输出。

启动前拒绝与活动的 `rm_vision.service` 共存，且发现容器中已有组件容器、
视觉 launch 或旧看门狗时会停止启动并提示人工核实，不清理未知进程。
这项保守检查可能阻止与其他组件容器同时运行；需要先核实已有程序归属。
Docker 最长等待 60 秒；错误保留在终端，等待 Enter。终端关闭后不等待输入。

## 日后切换与恢复

本机已完成旧方案切换。暂时禁用新登录启动：将
`~/.config/autostart/qyg-vision-autostart.desktop` 改为 `Hidden=true`，桌面快捷方式仍保留。

如需恢复旧方案：先停止新会话并卸载三个新入口，将备份中的两个旧 `.desktop`
复制回 `~/.config/autostart/`，然后经管理员认证执行
`systemctl enable --now rm_vision.service`。不要同时启用两套方案。

## 本次验证

- `bash -n`、Python 源码编译检查、`git diff --check` 通过。
- 三个已安装 `.desktop` 通过 `desktop-file-validate`。
- 本机未安装 shellcheck，未执行该检查。
- 容器内已安装的 rm_bringup launch 文件存在。
- 实际容器内以隔离测试父子进程替换硬件 launch：停止消息和连接 EOF 两种路径均
  清理全部活子进程，重复会话被拒绝，容器仍运行。
- 已验证旧服务运行时拒绝启动，并返回可读冲突信息。
- 切换后真实自瞄已在 GNOME 终端运行，相机、串口、检测和解算加载，进入 TRACKING。
- 真实会话防重复启动通过；向宿主会话发送 SIGINT 和 SIGHUP，验证对应停止路径后，
  容器内 launch、组件容器、Foxglove 和监督进程均已退出，随后可以重新启动。
  这是信号路径测试，未模拟实际键盘 Ctrl+C 或鼠标点击关闭按钮。
- 最终保留新的可见终端会话运行；未注销登录或重启，登录自启动待下一次登录验收。

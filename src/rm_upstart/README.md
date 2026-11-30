# rm_upstart

详细步骤见[开机自启动说明](开机自启动说明.md)。

## 容器开机自启动

在宿主机运行 `sudo bash src/rm_upstart/register_service.sh` 安装 systemd 服务。注册后默认为关闭；在 VS Code 仓库终端用根目录命令控制：

```bash
./vision as          # 只切换开机自启动
./vision aim         # 只切换当前自瞄并查看输出
./vision aim on      # 只启动当前自瞄
./vision aim off     # 只停止当前自瞄
./vision logs
./vision status
```

服务检查容器 `/ros_ws` 挂载指向当前仓库，然后启动现有 `rv_devel_` 容器并运行 `start_vision.sh`。它不会重建容器。监督器只向自己创建的 ROS 进程组发停止信号；手动启动的节点不受影响。日志可从 `logs` 命令或 `journalctl -u rm.service` 查看。

`./vision as` 只启用或禁用下次开机启动，不会改变当前自瞄状态。`./vision aim` 只启动或停止当前自瞄，不会改变开机启动设置。启动时命令在当前终端跟随日志；按 Ctrl+C 停止当前自瞄，但保留开机设置。打开工作区后，`.vscode/tasks.json` 会自动在专用终端运行 `./vision logs`；按 Ctrl+C 只退出日志查看。首次打开时需允许该 VS Code 任务。

注册脚本在替换已有但未运行的 `rm.service` 前创建时间戳备份；它拒绝覆盖正在运行的同名服务。服务启用后，Docker 和 `rm.service` 随系统启动。

## 旧 heartbeat 看门狗

`rm_watch_dog.sh` 通过 `ros2 topic echo` 检查 heartbeat，失联时会重启 ROS 节点。当前 systemd 服务不调用它；该脚本和 `rm_clean_up.sh` 留作旧实现参考。

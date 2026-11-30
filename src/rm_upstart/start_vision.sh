#!/usr/bin/env bash
# 容器内加载运行环境；由 supervisor 管理进程组和退出信号。
set -e

vision_workspace=/ros_ws
if [[ ! -r /opt/ros/humble/setup.bash || ! -r "$vision_workspace/install/setup.bash" ]]; then
    echo '缺少 ROS Humble 或 install/setup.bash，请先在容器内编译。' >&2
    exit 1
fi
source /opt/ros/humble/setup.bash
if [[ -r /opt/openvino/setupvars.sh ]]; then
    source /opt/openvino/setupvars.sh
elif [[ -r /usr/local/setupvars.sh ]]; then
    source /usr/local/setupvars.sh
fi
source "$vision_workspace/install/setup.bash"
cd -- "$vision_workspace"
exec ros2 launch rm_bringup bringup_SingleProcess.launch.py

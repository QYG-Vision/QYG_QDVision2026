#!/usr/bin/env bash
# 在宿主机注册服务；保留当前容器，安装后默认不启用。
set -euo pipefail

repo_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.." && pwd -P)"
service_user="${SUDO_USER:-$(id -un)}"

for value in "$repo_dir" "$service_user"; do
    if [[ "$value" == *[\$\%\"\\]* || "$value" == *$'\n'* || "$value" == *$'\r'* ]]; then
        echo '仓库路径或用户名含不支持的特殊字符。' >&2
        exit 1
    fi
done

unit_content="$(cat <<EOF
[Unit]
Description=QD Vision in existing Docker container
Requires=docker.service
Wants=network-online.target
After=docker.service network-online.target
StartLimitIntervalSec=0

[Service]
Type=simple
User=$service_user
WorkingDirectory=$repo_dir
ExecStart=/bin/bash "$repo_dir/src/rm_upstart/autostart.sh" run
ExecStop=/bin/bash "$repo_dir/src/rm_upstart/autostart.sh" stop
Restart=always
RestartSec=10s
TimeoutStartSec=0
TimeoutStopSec=45s

[Install]
WantedBy=multi-user.target
EOF
)"

if [[ "${1:-}" == --print-unit && $# == 1 ]]; then
    printf '%s\n' "$unit_content"
    exit 0
elif [[ $# != 0 ]]; then
    echo "用法：sudo bash $0 | bash $0 --print-unit" >&2
    exit 1
fi
if [[ "$EUID" != 0 || -f /.dockerenv || ! -d /run/systemd/system ]]; then
    echo '请在宿主机使用 sudo bash src/rm_upstart/register_service.sh。' >&2
    exit 1
fi

runuser -u "$service_user" -- bash "$repo_dir/src/rm_upstart/autostart.sh" check
if systemctl is-active --quiet rm.service; then
    echo '已有 rm.service 正在运行，请先确认用途并停止后再安装。' >&2
    exit 1
fi
if [[ -f /etc/systemd/system/rm.service ]]; then
    cp -p /etc/systemd/system/rm.service "/etc/systemd/system/rm.service.backup-$(date +%Y%m%d-%H%M%S)"
fi
printf '%s\n' "$unit_content" > /etc/systemd/system/rm.service
systemctl daemon-reload
systemctl disable rm.service
systemctl enable docker.service
echo '安装完成，开机自启动和当前自瞄均为关闭。切换开机自启动：./vision as'

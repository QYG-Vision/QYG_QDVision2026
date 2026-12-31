#!/usr/bin/env bash
set -euo pipefail
SCRIPT_DIR=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
if systemctl --user is-enabled --quiet qyg-vision.service; then
    # 开机服务已运行时，start 不会重复启动。关闭日志窗口不影响后台服务。
    exec gnome-terminal --title='自瞄调参' -- bash -c '
        systemctl --user start qyg-vision.service || exit 1
        run_id=$(systemctl --user show qyg-vision.service -p InvocationID --value)
        echo "这是后台服务日志。关闭本窗口不影响自瞄，停止请双击“停止自瞄”。"
        if [[ -n "$run_id" ]]; then
            exec journalctl -b "_SYSTEMD_INVOCATION_ID=$run_id" -n 60 -f
        fi
        exec journalctl -b --user-unit=qyg-vision.service -n 20 -f
    '
fi
# 本机已确认使用 GNOME；通过参数直接执行，不模拟输入。
exec gnome-terminal --title='自瞄调参' -- "$SCRIPT_DIR/run_vision_session.sh"

#!/usr/bin/env bash
set -euo pipefail
SCRIPT_DIR=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
# 本机已确认使用 GNOME；通过参数直接执行，不模拟输入。
exec gnome-terminal --title='自瞄调参' -- "$SCRIPT_DIR/run_vision_session.sh"

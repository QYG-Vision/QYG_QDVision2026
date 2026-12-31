#!/usr/bin/env bash
set -euo pipefail
SCRIPT_DIR=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
if systemctl --user is-active --quiet qyg-vision.service; then
    exec systemctl --user stop qyg-vision.service
fi
exec python3 "$SCRIPT_DIR/session.py" stop

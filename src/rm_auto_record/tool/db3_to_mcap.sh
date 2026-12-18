#!/usr/bin/env bash
# 使用容器内 ROS 2 的 SQLite3 和 MCAP 插件，按文件转换。
set -euo pipefail
if [[ $# != 1 || ! -d "$1" ]]; then
    echo "用法: $0 <包含 .db3 文件的目录>" >&2
    exit 2
fi
if ! command -v ros2 >/dev/null; then
    echo "请先加载 ROS 2 环境，例如 source /opt/ros/humble/setup.bash" >&2
    exit 1
fi

shopt -s nullglob
files=("$(realpath -- "$1")"/*.db3)
if (( ${#files[@]} == 0 )); then
    echo "未找到 .db3 文件" >&2
    exit 1
fi

for db3 in "${files[@]}"; do
    output="${db3%.db3}.mcap"
    if [[ -e "$output" || -L "$output" ]]; then
        echo "跳过已有文件 $output"
        continue
    fi
    # ros2 bag convert 生成一个目录，转换成功后仅保留原脚本约定的同名文件。
    (
        tmp=$(mktemp -d -- "${db3%/*}/.convert.XXXXXXXX")
        trap 'rm -rf -- "$tmp"' EXIT
        cd "$tmp"
        printf '%s\n' 'output_bags:' '  - uri: bag' '    storage_id: mcap' '    all: true' > options.yaml
        ros2 bag convert -i "$db3" sqlite3 -o options.yaml
        parts=(bag/*.mcap)
        if (( ${#parts[@]} != 1 )); then
            echo "转换未生成单个 MCAP 文件 $db3" >&2
            exit 1
        fi
        mv -n -- "${parts[0]}" "$output"
    )
    echo "已转换 $output"
done

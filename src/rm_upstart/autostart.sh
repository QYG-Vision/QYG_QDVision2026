#!/usr/bin/env bash
# 宿主机开关与服务入口：始终复用已创建的 rv_devel_ 容器。
set -euo pipefail

repo_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.." && pwd -P)"
container=rv_devel_
supervisor=/ros_ws/src/rm_upstart/vision_supervisor.py

verify_service() {
    local unit
    unit="$(systemctl cat rm.service)"
    if [[ "$unit" != *"$repo_dir/src/rm_upstart/autostart.sh\" run"* ]]; then
        echo '请先安装本版本服务：sudo bash src/rm_upstart/register_service.sh' >&2
        return 1
    fi
}

check_container() {
    local mounted_workspace
    mounted_workspace="$(docker inspect "$container" --format \
        '{{range .Mounts}}{{if eq .Destination "/ros_ws"}}{{.Source}}{{end}}{{end}}')"
    if [[ "$mounted_workspace" != "$repo_dir" ]]; then
        echo "$container 的 /ros_ws 不是当前仓库：$mounted_workspace" >&2
        return 1
    fi
}

case "${1:-status}" in
    check)
        check_container
        if [[ ! -r "$repo_dir/install/setup.bash" ]]; then
            echo '请先在容器内编译工作区。' >&2
            exit 1
        fi
        echo "检查通过：复用 $container，工作区为 $repo_dir"
        ;;
    verify-service)
        verify_service
        ;;
    run)
        check_container
        docker start "$container" >/dev/null
        exec docker exec "$container" python3 "$supervisor" run \
            bash /ros_ws/src/rm_upstart/start_vision.sh
        ;;
    stop)
        check_container
        if [[ "$(docker inspect "$container" --format '{{.State.Running}}')" == true ]]; then
            docker exec "$container" python3 "$supervisor" stop
        fi
        ;;
    on|off)
        if [[ -f /.dockerenv ]]; then
            echo '请在宿主机操作开关。' >&2
            exit 1
        fi
        verify_service
        if [[ "$1" == on ]]; then
            sudo systemctl enable rm.service
            echo '已开启开机自启动；当前自瞄状态未改变。'
        else
            sudo systemctl disable rm.service
            echo '已关闭开机自启动；当前自瞄状态未改变。'
        fi
        ;;
    status)
        printf '开机自启动：'; systemctl is-enabled rm.service || true
        printf '当前服务：'; systemctl is-active rm.service || true
        docker inspect "$container" --format '容器：{{.Name}} {{.State.Status}}'
        if [[ "$(docker inspect "$container" --format '{{.State.Running}}')" == true ]]; then
            docker exec "$container" python3 "$supervisor" status
        fi
        ;;
    logs)
        exec journalctl -u rm.service -f -n 80
        ;;
    *)
        echo "用法：bash $0 {on|off|status|logs|check}" >&2
        exit 1
        ;;
esac

#!/usr/bin/env python3
"""管理当前用户的开机服务、GNOME 登录入口和两个桌面快捷方式。"""
import argparse
import os
from pathlib import Path
import shutil
import subprocess

HERE = Path(__file__).resolve().parent
MARKER = 'X-QYG-Vision-Launcher=true'
SERVICE = 'qyg-vision.service'
UNIT_MARKER = '# Managed by QYG vision_desktop'


def quoted(path):
    # Desktop Entry 的字符串层和 Exec 参数层分别转义。
    value = str(path).replace('\\', '\\\\').replace('"', '\\"')
    value = value.replace('`', '\\`').replace('$', '\\$')
    return '"' + value.replace('\\', '\\\\').replace('%', '%%') + '"'


def install_boot_service(config):
    """让用户管理器随系统启动，保留桌面密码。本次不开启相机。"""
    unit = config / 'systemd/user' / SERVICE
    if unit.is_symlink() or (unit.exists() and UNIT_MARKER not in unit.read_text().splitlines()):
        raise RuntimeError(f'拒绝覆盖未知服务 {unit}')
    # systemd 的冒号前缀禁用环境变量展开。路径中的百分号仍需转义。
    script = str(HERE / 'run_vision_session.sh')
    script = script.replace('\\', '\\\\').replace('"', '\\"').replace('%', '%%')
    content = f'''{UNIT_MARKER}
[Unit]
Description=QYG Jetson vision

[Service]
Type=exec
ExecStart=:/usr/bin/bash "{script}" --boot
UnsetEnvironment=DISPLAY WAYLAND_DISPLAY XAUTHORITY
KillMode=mixed
TimeoutStopSec=45
Restart=on-failure
RestartSec=3s

[Install]
WantedBy=default.target
'''
    unit.parent.mkdir(parents=True, exist_ok=True)
    unit.write_text(content)
    subprocess.run(['systemd-analyze', '--user', 'verify', unit], check=True)
    subprocess.run(['loginctl', 'enable-linger'], check=True)
    subprocess.run(['systemctl', '--user', 'daemon-reload'], check=True)
    subprocess.run(['systemctl', '--user', 'enable', SERVICE], check=True)


def disable_boot_service(config, *, remove=False):
    """仅管理本启动器生成的单元，保留用户的其他后台服务和 linger 设置。"""
    unit = config / 'systemd/user' / SERVICE
    if unit.is_symlink() or not unit.is_file() or UNIT_MARKER not in unit.read_text().splitlines():
        return
    if remove:
        subprocess.run(['systemctl', '--user', 'disable', '--now', SERVICE], check=True)
        unit.unlink()
        subprocess.run(['systemctl', '--user', 'daemon-reload'], check=True)
    else:
        subprocess.run(['systemctl', '--user', 'disable', SERVICE], check=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument('--enable', action='store_true', help='启用下次桌面登录自启动')
    mode.add_argument('--disable', action='store_true', help='禁用开机和登录自启动，保留快捷方式')
    mode.add_argument('--boot', action='store_true', help='上电后台启动，禁用 GNOME 登录自启动')
    mode.add_argument('--uninstall', action='store_true', help='停止并移除开机服务，移除三个入口')
    args = parser.parse_args()
    if os.geteuid() == 0:
        parser.error('请以桌面用户运行，无需 sudo。')
    desktop = Path(subprocess.check_output(['xdg-user-dir', 'DESKTOP'], text=True).strip())
    config = Path(os.environ.get('XDG_CONFIG_HOME') or Path.home() / '.config')
    if not desktop.is_absolute() or not config.is_absolute():
        parser.error('无法确定桌面或用户配置目录。')
    login = config / 'autostart/qyg-vision-autostart.desktop'
    entries = [
        (desktop / '启动自瞄.desktop', '启动自瞄', 'open_vision_terminal.sh', 'utilities-terminal'),
        (desktop / '停止自瞄.desktop', '停止自瞄', 'stop_vision.sh', 'process-stop'),
        (login, '自瞄调参', 'open_vision_terminal.sh', 'utilities-terminal'),
    ]
    # 写入前检查所有入口，避免覆盖已有的其他启动器。
    for path, *_ in entries:
        if path.is_symlink() or (path.exists() and MARKER not in path.read_text().splitlines()):
            parser.error(f'拒绝覆盖或删除未知入口 {path}')
    if args.uninstall:
        disable_boot_service(config, remove=True)
        for path, *_ in entries:
            path.unlink(missing_ok=True)
            print(f'已移除 {path}')
        return
    for dependency in ('python3', 'docker', 'gnome-terminal', 'xdg-user-dir'):
        if not shutil.which(dependency):
            parser.error(f'缺少命令 {dependency}')
    for script in HERE.glob('*.sh'):
        if not os.access(script, os.X_OK):
            script.chmod(script.stat().st_mode | 0o100)

    if args.boot:
        install_boot_service(config)
    elif args.disable:
        disable_boot_service(config)
    elif args.enable and (config / 'systemd/user/default.target.wants' / SERVICE).exists():
        parser.error(f'开机服务已启用，请先执行 systemctl --user disable --now {SERVICE}')

    # 无参数重装时保留当前状态，首次安装由 --enable 明确启用。
    enabled = args.enable or (not args.boot and not args.disable and login.exists()
                              and 'Hidden=false' in login.read_text().splitlines())
    for path, name, script, icon in entries:
        content = ('[Desktop Entry]\nType=Application\n' + MARKER + '\n' +
                   f'Name={name}\nExec={quoted(HERE / script)}\n' +
                   f'Terminal=false\nIcon={icon}\n')
        if path == login:
            content += (f'Hidden={str(not enabled).lower()}\n'
                        f'X-GNOME-Autostart-enabled={str(enabled).lower()}\n')
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(content)
        path.chmod(0o755)
        if path != login and shutil.which('gio'):
            result = subprocess.run(['gio', 'set', str(path), 'metadata::trusted', 'true'])
            if result.returncode:
                print(f'请右键 {path.name}，选择“允许启动”。')
        print(path)
    if args.boot:
        print(f'开机服务已启用，登录自启已关闭。立即运行可执行 systemctl --user start {SERVICE}')
    elif args.disable:
        print('开机和登录自启动已关闭，当前会话和桌面快捷方式保留')
    else:
        print('下次登录桌面时自动启动自瞄' if enabled else '登录自启动已关闭，桌面快捷方式保留')


if __name__ == '__main__':
    main()

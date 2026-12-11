#!/usr/bin/env python3
"""只安装和卸载带有本启动器标记的桌面入口。"""
import os
from pathlib import Path
import subprocess
import sys

HERE = Path(__file__).resolve().parent
MARKER = 'X-QYG-Vision-Launcher=true'


def quoted(path):
    # Desktop Entry 的字符串层和 Exec 参数层分别转义。
    value = str(path).replace('\\', '\\\\').replace('"', '\\"')
    value = value.replace('`', '\\`').replace('$', '\\$')
    return '"' + value.replace('\\', '\\\\').replace('%', '%%') + '"'


def main():
    uninstall = sys.argv[1:] == ['uninstall']
    desktop = Path(subprocess.check_output(['xdg-user-dir', 'DESKTOP'], text=True).strip())
    config = Path(os.environ.get('XDG_CONFIG_HOME', str(Path.home() / '.config')))
    entries = [
        (desktop / '启动自瞄.desktop', '启动自瞄', 'open_vision_terminal.sh', False),
        (desktop / '停止自瞄.desktop', '停止自瞄', 'stop_vision.sh', False),
        (config / 'autostart/qyg-vision-autostart.desktop', '自瞄调参',
         'open_vision_terminal.sh', True),
    ]
    # 全部预检后再写入，未知同名文件一律保留。
    for path, _, _, _ in entries:
        if path.exists() and MARKER not in path.read_text():
            raise RuntimeError(f'拒绝覆盖或删除未知文件：{path}')
    if not uninstall:
        for dependency in ('python3', 'docker', 'gnome-terminal', 'xdg-user-dir'):
            subprocess.run(['which', dependency], check=True, stdout=subprocess.DEVNULL)
        for script in HERE.glob('*.sh'):
            script.chmod(script.stat().st_mode | 0o111)
    for path, name, script, autostart in entries:
        if uninstall:
            path.unlink(missing_ok=True)
        else:
            # 重装保留现有自启动状态；首次安装等待旧方案切换后再启用。
            enabled = path.exists() and 'Hidden=false' in path.read_text()
            content = ('[Desktop Entry]\nType=Application\n' + MARKER + '\n' +
                       f'Name={name}\nExec={quoted(HERE / script)}\n' +
                       'Terminal=false\nIcon=utilities-terminal\n')
            if autostart:
                content += f'Hidden={str(not enabled).lower()}\n'
            path.parent.mkdir(parents=True, exist_ok=True)
            path.write_text(content)
            path.chmod(0o755)
        print(path)
    if not uninstall:
        print('首次安装的登录自启动暂为 Hidden=true；切换旧自启动后改为 false。')
        print('切换后请注销并重新登录，验证只弹出一个终端。')


if __name__ == '__main__':
    main()

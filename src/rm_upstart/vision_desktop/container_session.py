#!/usr/bin/env python3
"""通过心跳连接管理一次前台启动；连接消失后清理专属进程组。"""
import fcntl
import os
from pathlib import Path
import select
import signal
import subprocess
import sys
import time


def main():
    lock = open('/tmp/qyg-vision-session.lock', 'a')
    try:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
    except BlockingIOError:
        print('[自瞄启动器] 自瞄已经运行，本次不会重复启动。', flush=True)
        return 1
    for path in ('/opt/ros/humble/setup.bash', '/ros_ws/install/setup.bash'):
        if not Path(path).is_file():
            raise RuntimeError(f'{path} 不存在，请先在容器内编译工作空间。')
    command = ('source /opt/ros/humble/setup.bash && '
               'source /ros_ws/install/setup.bash && '
               'test -f "$(ros2 pkg prefix --share rm_bringup)/launch/'
               'bringup_SingleProcess.launch.py" && '
               'exec ros2 launch rm_bringup bringup_SingleProcess.launch.py')
    print('[自瞄启动器] 加载 ROS 环境，执行 ros2 launch rm_bringup '
          'bringup_SingleProcess.launch.py；按 Ctrl+C 停止。', flush=True)
    child = subprocess.Popen(['bash', '-c', command], start_new_session=True,
                             stdin=subprocess.DEVNULL)
    stopped = False
    last = time.monotonic()
    try:
        while child.poll() is None:
            if select.select([sys.stdin.buffer], [], [], 1)[0]:
                data = os.read(sys.stdin.fileno(), 4096)
                if not data or b'stop' in data:
                    stopped = True
                    break
                last = time.monotonic()
            if time.monotonic() - last > 10:
                print('[自瞄启动器] 心跳中断，清理本次自瞄。', flush=True)
                stopped = True
                break
    finally:
        # 即使 launch 已退出，也清理同组中尚未退出的子进程。
        for sig, timeout in ((signal.SIGINT, 8), (signal.SIGTERM, 4),
                             (signal.SIGKILL, 2)):
            try:
                os.killpg(child.pid, sig)
            except ProcessLookupError:
                break
            deadline = time.monotonic() + timeout
            while time.monotonic() < deadline:
                child.poll()
                try:
                    os.killpg(child.pid, 0)
                except ProcessLookupError:
                    break
                time.sleep(0.1)
            else:
                continue
            break
        child.wait()
    return 0 if stopped else child.returncode


if __name__ == '__main__':
    try:
        sys.exit(main())
    except Exception as error:
        print(f'[自瞄启动器] {error}', file=sys.stderr, flush=True)
        sys.exit(1)

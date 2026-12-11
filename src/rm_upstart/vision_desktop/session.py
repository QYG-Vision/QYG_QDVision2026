#!/usr/bin/env python3
"""宿主端启动器：锁、Docker 就绪检查和可验证的停止通道。"""
import fcntl
import os
from pathlib import Path
import select
import signal
import socket
import subprocess
import sys
import time

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[2]
RUNTIME = Path(os.environ.get('XDG_RUNTIME_DIR', f'/run/user/{os.getuid()}')) / 'qyg-vision'


def run(*args, **kwargs):
    return subprocess.run(args, check=True, **kwargs)


def main():
    RUNTIME.mkdir(mode=0o700, parents=True, exist_ok=True)
    address = str(RUNTIME / 'stop.sock')
    if sys.argv[1:] == ['stop']:
        with socket.socket(socket.AF_UNIX) as client:
            try:
                client.connect(address)
                client.sendall(b'stop')
                print('[自瞄启动器] 已请求停止；最多等待 20 秒完成清理。')
            except (FileNotFoundError, ConnectionRefusedError):
                print('[自瞄启动器] 没有本启动器管理的会话。')
        return 0
    lock = open(RUNTIME / 'session.lock', 'a')
    try:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
    except BlockingIOError:
        raise RuntimeError('自瞄会话已经运行，本次不会重复启动。')
    stopping = False

    def stop(_sig, _frame):
        nonlocal stopping
        stopping = True

    for sig in (signal.SIGINT, signal.SIGHUP, signal.SIGTERM):
        signal.signal(sig, stop)
    if subprocess.run(['systemctl', 'is-active', '--quiet', 'rm_vision.service']).returncode == 0:
        raise RuntimeError('既有 rm_vision.service 正在运行，请先经用户同意切换旧自启动。')
    run('docker', 'compose', 'config', '--quiet', cwd=ROOT)
    print('[自瞄启动器] 正在等待 Docker（最长 60 秒）……', flush=True)
    deadline = time.monotonic() + 60
    while True:
        result = subprocess.run(['docker', 'info'], capture_output=True, text=True, timeout=5)
        if result.returncode == 0:
            break
        if stopping:
            return 0
        if time.monotonic() >= deadline:
            raise RuntimeError('Docker 未就绪，请检查服务和当前用户权限：\n' + result.stderr)
        time.sleep(1)
    print('[自瞄启动器] Docker 已就绪。', flush=True)
    info = subprocess.run(['docker', 'inspect', 'rv_devel_', '--format',
                           '{{index .Config.Labels "com.docker.compose.project.working_dir"}}'],
                          capture_output=True, text=True)
    if info.returncode:
        run('docker', 'compose', 'up', '-d', 'rv_devel', cwd=ROOT)
    elif info.stdout.strip() != str(ROOT):
        raise RuntimeError('rv_devel_ 不属于当前仓库，拒绝使用。')
    run('docker', 'start', 'rv_devel_')
    # 防止与不由本启动器管理的已有视觉 launch/组件容器并行运行。
    processes = subprocess.check_output(['docker', 'exec', 'rv_devel_', 'ps', '-eo', 'args='], text=True)
    if any(('ros2 launch rm_bringup' in line or 'component_container' in line or
            'rm_watch_dog.sh' in line) for line in processes.splitlines()):
        raise RuntimeError('容器内存在 ROS 组件容器、视觉 launch 或看门狗，请人工核实后再启动。')
    if stopping:
        return 0
    Path(address).unlink(missing_ok=True)
    with socket.socket(socket.AF_UNIX) as server:
        server.bind(address)
        server.listen(1)
        child = subprocess.Popen(['docker', 'exec', '-i', 'rv_devel_', 'python3', '-u',
                                  '/ros_ws/src/rm_upstart/vision_desktop/container_session.py'],
                                 stdin=subprocess.PIPE, start_new_session=True)
        try:
            while child.poll() is None:
                if select.select([server], [], [], 0.5)[0]:
                    connection, _ = server.accept()
                    connection.close()
                    stopping = True
                child.stdin.write(b'stop\n' if stopping else b'heartbeat\n')
                child.stdin.flush()
                if stopping:
                    child.stdin.close()
                    break
            return child.wait(timeout=30)
        finally:
            if not child.stdin.closed:
                child.stdin.close()
            Path(address).unlink(missing_ok=True)


if __name__ == '__main__':
    try:
        code = main()
    except Exception as error:
        print(f'[自瞄启动器] {error}', file=sys.stderr, flush=True)
        code = 1
    if code and sys.stdin.isatty():
        try:
            input('按 Enter 关闭终端……')
        except (EOFError, KeyboardInterrupt):
            pass
    sys.exit(code)

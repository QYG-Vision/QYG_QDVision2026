#!/usr/bin/env python3
"""管理宿主机桌面或开机会话，复用当前 Jetson 容器。"""
import fcntl
import json
import os
from pathlib import Path
import select
import signal
import socket
import subprocess
import sys
import time

ROOT = Path(__file__).resolve().parents[3]
RUNTIME = Path(os.environ.get('XDG_RUNTIME_DIR') or f'/run/user/{os.getuid()}') / 'qyg-vision'
CONTAINER = 'rv_devel_'
WORKSPACE = '/ros_ws'
SESSION = WORKSPACE + '/src/rm_upstart/vision_desktop/container_session.py'


def check_workspace(info):
    """核对真实挂载和 Jetson 配置，防止误用其他工程或普通开发容器。"""
    source = next((m['Source'] for m in info['Mounts'] if m['Destination'] == WORKSPACE), None)
    if not source or Path(source).resolve() != ROOT:
        raise RuntimeError(f'{CONTAINER} 的 /ros_ws 没有挂载当前仓库 {ROOT}。')
    config = info['Config']
    if 'RM_VISION_PROFILE=jetson' not in (config.get('Env') or []):
        raise RuntimeError('容器缺少 Jetson 配置，请核对 docker-compose.jetson.yaml。')
    command = ' '.join(config.get('Cmd') or [])
    if any(name in command for name in ('rm_watch_dog.sh', 'start_vision.sh', 'ros2 launch')):
        raise RuntimeError('容器自身已配置视觉启动命令，请先确认原有自启动方式。')


def prepare_container(stopped, check_only):
    """等待 Docker，复用已核实的容器。检查模式不启动容器。"""
    if subprocess.run(['systemctl', 'is-active', '--quiet', 'rm.service', 'rm_vision.service'],
                      timeout=5).returncode == 0:
        raise RuntimeError('已有视觉服务正在运行，请先检查 rm.service 和 rm_vision.service。')
    print('[自瞄启动器] 正在等待 Docker（最长 60 秒）…', flush=True)
    deadline = time.monotonic() + 60
    while not stopped(0):
        try:
            result = subprocess.run(['docker', 'info'], capture_output=True, text=True, timeout=5)
            if result.returncode == 0:
                break
            reason = result.stderr.strip()
        except subprocess.TimeoutExpired:
            reason = '连接超时'
        if time.monotonic() >= deadline:
            raise RuntimeError(f'Docker 未就绪，请检查服务和权限。{reason}')
        if stopped(1):
            return None
    else:
        return None

    result = subprocess.run(['docker', 'container', 'inspect', CONTAINER],
                            capture_output=True, text=True, timeout=10)
    if result.returncode:
        raise RuntimeError(f'无法读取 {CONTAINER}，请先准备 Jetson 容器。{result.stderr.strip()}')
    info = json.loads(result.stdout)[0]
    check_workspace(info)
    # 使用已验证的 ID，避免检查后同名容器被替换。
    container = info['Id']
    if not info['State']['Running']:
        if check_only:
            raise RuntimeError(f'{CONTAINER} 已停止，检查模式不会启动容器。')
        if stopped(0):
            return None
        subprocess.run(['docker', 'start', container], check=True, timeout=30)
    print(f'[自瞄启动器] 复用 {CONTAINER}，镜像 {info["Config"]["Image"]}', flush=True)
    processes = subprocess.check_output(['docker', 'exec', container, 'ps', '-eo', 'args='],
                                        text=True, timeout=10)
    if any(name in processes for name in ('ros2 launch rm_bringup', 'component_container',
                                          'rm_watch_dog.sh', 'vision_supervisor.py')):
        raise RuntimeError('容器内已有视觉、ROS 组件容器或看门狗，未启动第二套程序。')
    return container


def run_session(stopped, check_only, *, feedback_only=False, boot=False):
    container = prepare_container(stopped, check_only)
    if not container or stopped(0):
        return 0
    # Docker exec 不加载交互式 shell 的环境。先加载这台机器已编译的工作区。
    options = ['-e', 'RM_VISION_FEEDBACK_ONLY=1'] if feedback_only else []
    command = ['docker', 'exec', '-i', *options, '-w', WORKSPACE, container, 'bash', '-c',
               'source /opt/ros/humble/setup.bash && source /ros_ws/install/setup.bash && '
               'exec python3 -u "$@"', 'qyg-vision', SESSION]
    if check_only:
        return subprocess.call(command + ['--check'], stdin=subprocess.DEVNULL, timeout=20)
    if boot:
        command.append('--boot')

    child = subprocess.Popen(command, stdin=subprocess.PIPE, start_new_session=True)
    try:
        while child.poll() is None:
            stop = stopped(0.5)
            try:
                child.stdin.write(b'stop\n' if stop else b'heartbeat\n')
                child.stdin.flush()
            except BrokenPipeError:
                break
            if stop:
                break
    finally:
        try:
            child.stdin.close()
        except BrokenPipeError:
            pass
    return child.wait(timeout=30)


def receive_stop(server, timeout):
    """读完停止请求再关闭连接，避免快捷方式写入时遇到断管。"""
    if not select.select([server], [], [], timeout)[0]:
        return False
    connection, _ = server.accept()
    with connection:
        connection.settimeout(1)
        try:
            return connection.recv(4, socket.MSG_WAITALL) == b'stop'
        except (ConnectionError, TimeoutError):
            return False


def main():
    if sys.argv[1:] not in ([], ['stop'], ['--check'], ['--feedback-only'], ['--boot']):
        print('用法：session.py [--check|--feedback-only|--boot|stop]', file=sys.stderr)
        return 2
    RUNTIME.mkdir(mode=0o700, parents=True, exist_ok=True)
    address = str(RUNTIME / 'stop.sock')
    if sys.argv[1:] == ['stop']:
        with socket.socket(socket.AF_UNIX) as client:
            try:
                client.connect(address)
                client.sendall(b'stop')
                print('[自瞄启动器] 已请求停止当前会话。')
            except (FileNotFoundError, ConnectionError):
                print('[自瞄启动器] 当前没有由启动器管理的会话。')
        return 0

    with open(RUNTIME / 'session.lock', 'a') as lock, socket.socket(socket.AF_UNIX) as server:
        try:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            raise RuntimeError('已有自瞄会话，本次不会重复启动。') from None
        stopping = False

        def stop(_sig, _frame):
            nonlocal stopping
            stopping = True

        def stopped(timeout):
            nonlocal stopping
            if not stopping and receive_stop(server, timeout):
                stopping = True
            return stopping

        # 等待 Docker 和串口期间也允许用桌面快捷方式停止。
        Path(address).unlink(missing_ok=True)
        server.bind(address)
        server.listen(1)
        signals = (signal.SIGINT, signal.SIGHUP, signal.SIGTERM)
        previous = {sig: signal.signal(sig, stop) for sig in signals}
        try:
            return run_session(stopped, sys.argv[1:] == ['--check'],
                               feedback_only=sys.argv[1:] == ['--feedback-only'],
                               boot=sys.argv[1:] == ['--boot'])
        finally:
            Path(address).unlink(missing_ok=True)
            # 报错后等待用户按 Enter 时仍可用 Ctrl+C 关闭终端。
            for sig, handler in previous.items():
                signal.signal(sig, handler)


if __name__ == '__main__':
    try:
        code = main()
    except Exception as error:
        print(f'[自瞄启动器] {error}', file=sys.stderr, flush=True)
        code = 1
    if code and sys.argv[1:] in ([], ['--feedback-only']) and sys.stdin.isatty():
        try:
            input('按 Enter 关闭终端…')
        except (EOFError, KeyboardInterrupt, OSError):
            pass
    sys.exit(code)

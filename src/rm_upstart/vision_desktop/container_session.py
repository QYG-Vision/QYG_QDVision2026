#!/usr/bin/env python3
"""在 Jetson 容器内管理一次前台 launch，连接断开时清理专属进程组。"""
import fcntl
import os
from pathlib import Path
import select
import shutil
import signal
import subprocess
import sys
import time

LAUNCH = ['ros2', 'launch', 'rm_bringup', 'bringup_SingleProcess.launch.py']


def check_install():
    """从 ROS 实际使用的安装目录读取配置，不打开串口或相机。"""
    import yaml
    from ament_index_python.packages import get_package_share_directory

    if not shutil.which('ros2') or os.environ.get('RM_VISION_PROFILE') != 'jetson':
        raise RuntimeError('请核对 ROS 2 和 Jetson 容器环境。')
    share = Path(get_package_share_directory('rm_bringup'))
    launch = share / 'launch' / LAUNCH[-1]
    if not launch.is_file():
        raise RuntimeError(f'找不到 {launch}，请先编译工作区。')
    config = share / 'config'
    params = yaml.safe_load((config / 'launch_params.yaml').read_text())
    params.update(yaml.safe_load((config / 'jetson/launch_params.yaml').read_text()))
    backend = os.getenv('RM_VISION_INFERENCE_BACKEND', '') or '默认'
    print(f'[自瞄启动器] 入口 {launch}，推理后端 {backend}')
    camera = not (params.get('replay') or params.get('video_player'))
    if params.get('replay') or params.get('virtual_serial'):
        return None, camera
    port = params.get('serial_port') or params.get('serial_monitor_port')
    if not port or os.path.dirname(port) != '/dev/serial/by-id':
        raise RuntimeError('请核对 Jetson 的固定串口配置。')
    return Path(port), camera


def hik_camera_ready():
    """USB 热插拔时，等海康设备和对应的容器设备节点都出现。"""
    for vendor in Path('/sys/bus/usb/devices').glob('*/idVendor'):
        try:
            if vendor.read_text().strip() != '2bdf':
                continue
            bus = int((vendor.parent / 'busnum').read_text())
            device = int((vendor.parent / 'devnum').read_text())
            if Path(f'/dev/bus/usb/{bus:03d}/{device:03d}').is_char_device():
                return True
        except (OSError, ValueError):
            # 枚举期间设备可能刚被拔走。
            continue
    return False


class HostConnection:
    """只接收宿主启动器的心跳和停止指令，不监控 ROS 话题。"""

    def __init__(self):
        self.last = time.monotonic()

    def alive(self):
        if select.select([sys.stdin.buffer], [], [], 0.5)[0]:
            data = os.read(sys.stdin.fileno(), 4096)
            if not data or b'stop' in data:
                return False
            self.last = time.monotonic()
        if time.monotonic() - self.last > 10:
            print('[自瞄启动器] 宿主心跳中断，清理本次会话。')
            return False
        return True


def stop_group(child):
    """仅清理本次 launch 的进程组，即使启动进程已退出也要检查子进程。"""
    for sig, timeout in ((signal.SIGINT, 8), (signal.SIGTERM, 4), (signal.SIGKILL, 2)):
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
                return child.wait()
            time.sleep(0.1)
    return child.wait(timeout=2)


def wait_for_devices(port, host, *, boot, camera):
    """开机时持续等待指定串口和相机，同时响应停止请求，不占用设备。"""
    if boot and port is None:
        raise RuntimeError('开机服务需要真实串口，请关闭 Jetson 配置中的 replay 和 virtual_serial。')
    deadline = None if boot else time.monotonic() + 30
    last_message = None
    # 每次心跳后重新核对串口，避免等相机期间串口已被拔走。
    while host.alive():
        if port and not port.is_char_device():
            if deadline is not None and time.monotonic() >= deadline:
                raise RuntimeError(f'未检测到 {port}。请检查连接后双击“启动自瞄”。')
            note = '无超时，接入后自动启动' if boot else '最长 30 秒'
            message = f'正在等待串口 {port}（{note}）'
        elif boot and camera and not hik_camera_ready():
            message = '串口已就绪，等待海康 USB 相机…'
        else:
            return True
        if message != last_message:
            print('[自瞄启动器]', message, flush=True)
            last_message = message
    return False


def supervise(port, host, *, boot=False, camera=False):
    if not wait_for_devices(port, host, boot=boot, camera=camera):
        return 0
    if port:
        print(f'[自瞄启动器] 使用配置的物理串口 {port}')
    print('[自瞄启动器] 执行', ' '.join(LAUNCH))
    child = subprocess.Popen(LAUNCH, start_new_session=True, stdin=subprocess.DEVNULL)
    stopped = False
    device_lost = False
    try:
        while child.poll() is None:
            if not host.alive():
                stopped = True
                break
            # 启动后也持续检查设备。USB 串口掉线时，串口驱动可能只会停止
            # 收发而不退出 ROS，必须主动结束本次 launch，让开机服务重试。
            if port and not port.is_char_device():
                print('[自瞄启动器] 检测到串口掉线，停止当前 ROS，等待设备重连。', flush=True)
                device_lost = True
                break
            if boot and camera and not hik_camera_ready():
                print('[自瞄启动器] 检测到相机掉线，停止当前 ROS，等待设备恢复。', flush=True)
                device_lost = True
                break
    finally:
        stop_group(child)
    if device_lost:
        # 让 qyg-vision.service 的 Restart=on-failure 生效。
        return 1
    return 0 if stopped else child.returncode


def main():
    if sys.argv[1:] not in ([], ['--check'], ['--boot']):
        return 2
    with open('/tmp/qyg-vision-session.lock', 'a') as lock:
        try:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            raise RuntimeError('容器内已有自瞄会话，未启动第二套。') from None
        port, camera = check_install()
        if sys.argv[1:] == ['--check']:
            if port and not port.is_char_device():
                raise RuntimeError(f'未检测到配置的串口 {port}。')
            print('[自瞄启动器] 启动入口和配置检查通过，未启动 ROS 节点。')
            return 0
        return supervise(port, HostConnection(), boot=sys.argv[1:] == ['--boot'], camera=camera)


if __name__ == '__main__':
    try:
        sys.exit(main())
    except Exception as error:
        print(f'[自瞄启动器] {error}', file=sys.stderr, flush=True)
        sys.exit(1)

#!/usr/bin/env python3
"""在容器内管理一个自瞄进程组，停止时不影响手动启动的其他 ROS 进程。"""

import fcntl
import os
from pathlib import Path
import signal
import subprocess
import sys
import time


def try_lock(lock_file):
    """尝试独占锁；返回是否成功，用于识别仍在运行的监督进程。"""
    try:
        fcntl.flock(lock_file, fcntl.LOCK_EX | fcntl.LOCK_NB)
        return True
    except BlockingIOError:
        return False


def stop_group(child):
    """依次发送中断、终止和强制退出信号，只清理本服务的进程组。"""
    for sig, timeout in ((signal.SIGINT, 20), (signal.SIGTERM, 5), (signal.SIGKILL, 2)):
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
                return
            time.sleep(0.1)
    child.wait()


def main():
    """处理 run、stop、status，返回供 Docker/systemd 判断的退出码。"""
    if len(sys.argv) < 2 or sys.argv[1] not in ("run", "stop", "status"):
        print("用法：vision_supervisor.py {run COMMAND...|stop|status}", file=sys.stderr)
        return 2
    action = sys.argv[1]
    if action == "run" and len(sys.argv) < 3:
        return 2
    with open("/run/rm-vision.lock", "a+", encoding="utf-8") as lock_file:
        acquired = try_lock(lock_file)
        if action != "run":
            if acquired:
                print("服务管理的自瞄：停止")
                return 0
            lock_file.seek(0)
            pid = int(lock_file.read().strip())
            if action == "status":
                print(f"服务管理的自瞄：运行中（PID {pid}）")
                return 0
            command = Path(f"/proc/{pid}/cmdline").read_bytes().split(b"\0")
            if os.fsencode(str(Path(__file__).resolve())) not in command or b"run" not in command:
                raise RuntimeError("监督进程身份校验失败，未发送停止信号")
            os.kill(pid, signal.SIGTERM)
            deadline = time.monotonic() + 35
            while not try_lock(lock_file):
                if time.monotonic() >= deadline:
                    raise TimeoutError("等待自瞄停止超时")
                time.sleep(0.1)
            print("服务管理的自瞄：已停止")
            return 0
        if not acquired:
            print("自瞄监督进程已运行，请勿重复启动。", file=sys.stderr)
            return 1

        stopping = False

        def request_stop(signum, frame):
            """信号处理仅设置退出标志，清理由主循环完成。"""
            nonlocal stopping
            stopping = True

        signal.signal(signal.SIGTERM, request_stop)
        signal.signal(signal.SIGINT, request_stop)
        lock_file.seek(0)
        lock_file.truncate()
        lock_file.write(str(os.getpid()))
        lock_file.flush()
        child = None
        try:
            delay = int(os.environ.get("RM_VISION_START_DELAY", "5"))
            if delay < 0:
                raise ValueError("RM_VISION_START_DELAY 必须是非负整数")
            deadline = time.monotonic() + delay
            while not stopping and time.monotonic() < deadline:
                time.sleep(0.1)
            if stopping:
                return 0
            child = subprocess.Popen(sys.argv[2:], start_new_session=True)
            while not stopping and child.poll() is None:
                time.sleep(0.1)
            return 0 if stopping else max(1, child.returncode or 0)
        finally:
            if child is not None:
                stop_group(child)
            lock_file.seek(0)
            lock_file.truncate()


if __name__ == "__main__":
    sys.exit(main())

"""双向串口自检。默认使用伪终端，也可指定一对互联的独立测试串口。

仅交换 24 字节 ASCII 测试数据，不连接 ROS。请勿使用电控或其他在用设备。
"""

import argparse
from contextlib import ExitStack
import os
import select
import sys
import termios
import time
import tty


def open_pair(stack, ports):
    if not ports:
        master, slave = os.openpty()
        stack.callback(os.close, master)
        stack.callback(os.close, slave)
        tty.setraw(slave)
        return master, slave

    if os.path.samefile(*ports):
        raise ValueError("需要两个不同的测试串口")
    pair = []
    for path in ports:
        fd = os.open(path, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
        stack.callback(os.close, fd)
        saved = termios.tcgetattr(fd)
        stack.callback(termios.tcsetattr, fd, termios.TCSANOW, saved)
        tty.setraw(fd, termios.TCSANOW)
        attrs = termios.tcgetattr(fd)
        attrs[2] &= ~(termios.CSTOPB | termios.CRTSCTS)
        attrs[2] |= termios.CLOCAL | termios.CREAD
        attrs[4] = attrs[5] = termios.B921600
        termios.tcsetattr(fd, termios.TCSANOW, attrs)
        pair.append(fd)
    return pair


def transfer(source, dest, payload):
    """在同一个超时窗口内完成一次发送、接收及逐字节核对。"""
    deadline = time.monotonic() + 1.0
    sent = 0
    while sent < len(payload):
        if not select.select([], [source], [], max(0, deadline - time.monotonic()))[1]:
            raise TimeoutError("发送超时")
        n = os.write(source, payload[sent:])
        if not n:
            raise OSError("写入中断")
        sent += n
    result = bytearray()
    while len(result) < len(payload):
        if not select.select([dest], [], [], max(0, deadline - time.monotonic()))[0]:
            raise TimeoutError(f"接收超时，收到 {len(result)}/{len(payload)} 字节")
        chunk = os.read(dest, len(payload) - len(result))
        if not chunk:
            raise OSError("对端断开")
        result.extend(chunk)
    if result != payload:
        raise ValueError("测试数据不一致")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--ports", nargs=2, metavar=("A", "B"),
                        help="两只独立测试串口，921600 8N1，默认仅使用伪终端")
    args = parser.parse_args()
    with ExitStack() as stack:
        a, b = open_pair(stack, args.ports)
        print("双串口测试" if args.ports else "伪终端测试")
        for label, source, dest in (("A->B", a, b), ("B->A", b, a)):
            payload = f"UART TEST {label} {time.monotonic_ns() % 10**8:08d}\n".encode("ascii")
            transfer(source, dest, payload)
            print(f"{label} 通过，{len(payload)} 字节")


if __name__ == "__main__":
    try:
        main()
    except (OSError, ValueError, termios.error) as exc:
        sys.exit(f"串口测试失败：{exc}")

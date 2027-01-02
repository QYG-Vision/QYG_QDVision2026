"""把本机只读预览转给指定的局域网客户端，随桥接进程启停。"""

import asyncio
import errno
import ipaddress
import signal
import socket
import sys


async def copy_stream(reader, writer):
    while True:
        data = await reader.read(65536)
        if not data:
            return
        writer.write(data)
        await writer.drain()


async def start_relay(relay, address, port, stopped):
    """开机时网卡可能尚未分配地址。只等待指定地址，不扩大监听范围。"""
    waiting = False
    while not stopped.is_set():
        try:
            return await asyncio.start_server(relay, address, port, limit=65536)
        except OSError as error:
            if error.errno != errno.EADDRNOTAVAIL:
                raise
            if not waiting:
                print(f'预览正在等待本机地址 {address}，不影响视觉运行。', flush=True)
                waiting = True
            try:
                await asyncio.wait_for(stopped.wait(), timeout=2)
            except asyncio.TimeoutError:
                pass
    return None


async def serve(address, viewer, port):
    lan = ipaddress.IPv4Interface(address + '/24')
    viewers = {ipaddress.IPv4Address(item.strip()) for item in viewer.split(',') if item.strip()}
    if (
        not viewers
        or not lan.ip.is_private
        or lan.ip.is_loopback
        or any(peer not in lan.network for peer in viewers)
    ):
        raise ValueError('预览地址和客户端必须在同一私有 /24 网段')
    clients = set()

    async def relay(reader, writer):
        peer = ipaddress.IPv4Address(writer.get_extra_info('peername')[0])
        if peer not in viewers or len(clients) >= 2:
            writer.close()
            return
        clients.add(writer)
        upstream = None
        tasks = []
        try:
            writer.get_extra_info('socket').setsockopt(socket.SOL_SOCKET, socket.SO_SNDBUF, 65536)
            writer.transport.set_write_buffer_limits(high=65536)
            source, upstream = await asyncio.open_connection('127.0.0.1', port, limit=65536)
            tasks = [asyncio.create_task(copy_stream(source, writer)),
                     asyncio.create_task(copy_stream(reader, upstream))]
            await asyncio.wait(tasks, return_when=asyncio.FIRST_COMPLETED)
        except OSError as error:
            print(f'预览连接未建立，{error}', flush=True)
        finally:
            for task in tasks:
                task.cancel()
            if upstream:
                upstream.close()
            writer.close()
            clients.discard(writer)
            await asyncio.gather(*tasks, return_exceptions=True)

    stopped = asyncio.Event()
    for sig in (signal.SIGINT, signal.SIGTERM):
        asyncio.get_running_loop().add_signal_handler(sig, stopped.set)
    server = await start_relay(relay, address, port, stopped)
    if server is None:
        return
    async with server:
        viewer_text = ', '.join(map(str, sorted(viewers, key=str)))
        print(f'Foxglove ws://{address}:{port}  只接受 {viewer_text}', flush=True)
        await stopped.wait()


if __name__ == '__main__':
    asyncio.run(serve(sys.argv[1], sys.argv[2], int(sys.argv[3])))

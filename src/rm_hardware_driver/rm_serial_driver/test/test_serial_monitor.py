"""用伪终端回归串口节点的监测模式，禁止打开任何真实串口。"""

import os
from pathlib import Path
import pty
import select
import signal
import subprocess
import tempfile
import time
import unittest


class SerialMonitorTest(unittest.TestCase):
    def run_node(self, port, wire_format, *, master=None):
        build = Path(os.environ['SERIAL_TEST_BUILD'])
        env = os.environ.copy()
        env['LD_LIBRARY_PATH'] = str(build) + ':' + env.get('LD_LIBRARY_PATH', '')
        env.update(ROS_LOCALHOST_ONLY='1', ROS_DOMAIN_ID='93')
        with tempfile.TemporaryDirectory() as tmp:
            env['ROS_LOG_DIR'] = tmp
            log = Path(tmp) / 'monitor.log'
            with log.open('w') as output:
                # 即使监测参数失效，通用端口也只能指向临时目录内的空路径。
                proc = subprocess.Popen([
                    str(build / 'rm_serial_driver_node'), '--ros-args',
                    '-p', 'monitor_port:=' + port, '-p', 'port_name:=' + tmp + '/missing',
                    '-p', 'wire_format:=' + wire_format,
                ], cwd=tmp, env=env, stdout=output, stderr=subprocess.STDOUT)
                try:
                    if master is not None:
                        deadline = time.monotonic() + 8
                        while 'Monitoring frame validity' not in log.read_text():
                            self.assertIsNone(proc.poll(), log.read_text())
                            self.assertLess(time.monotonic(), deadline, log.read_text())
                            time.sleep(0.1)
                        os.write(master, b'\xa5' + bytes(22) + b'\x5a')
                        self.assertFalse(select.select([master], [], [], 0.5)[0])
                    else:
                        time.sleep(2)
                finally:
                    if proc.poll() is None:
                        proc.send_signal(signal.SIGINT)
                    try:
                        proc.wait(timeout=4)
                    except subprocess.TimeoutExpired:
                        proc.kill()
                        proc.wait()
                        self.fail('串口节点没有按时退出')
            text = log.read_text()
            self.assertEqual(proc.returncode, 0, text)
            self.assertNotIn('Subscribe to topic', text)
            return text

    def test_no_device_or_incompatible_version(self):
        with tempfile.TemporaryDirectory() as tmp:
            port = tmp + '/missing'
            self.assertIn('incompatible wire_format', self.run_node(port, 'other'))
            self.assertEqual(self.run_node(port, 'qd24-a5-5a').count('Serial disabled:'), 1)

    def test_monitor_has_no_output(self):
        master, slave = pty.openpty()
        try:
            text = self.run_node(os.ttyname(slave), 'qd24-a5-5a-us', master=master)
            self.assertIn('First decodable frame', text)
        finally:
            os.close(master)
            os.close(slave)

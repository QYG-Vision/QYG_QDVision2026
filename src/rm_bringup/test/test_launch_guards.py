"""只构造启动描述和检查资源锁，不启动 ROS 组件或访问真实设备。"""

import os
from pathlib import Path
import runpy
import stat
from types import SimpleNamespace
import unittest
from unittest.mock import patch
import uuid

from launch import LaunchContext
from launch_ros.utilities import evaluate_parameters, normalize_parameters
import yaml


ROOT = Path(__file__).resolve().parents[1]
MODULE = runpy.run_path(str(ROOT / 'launch' / 'bringup_SingleProcess.launch.py'))
PORT = '/dev/serial/by-id/test-device'


class LaunchGuards(unittest.TestCase):
    def test_duplicate_launch_blocked_until_release(self):
        address = '\0test.qdvision.' + uuid.uuid4().hex
        first = LaunchContext()
        second = LaunchContext()
        claim = MODULE['claim_instance']
        claim(first, address=address)
        try:
            with self.assertRaisesRegex(RuntimeError, '已有主程序'):
                claim(second, address=address)
        finally:
            first.locals.qdvision_instance_guard.close()
        claim(second, address=address)
        second.locals.qdvision_instance_guard.close()

    def test_missing_port_never_falls_back(self):
        with self.assertRaises(ValueError):
            MODULE['monitor_params']({})
        with self.assertRaises(ValueError):
            MODULE['monitor_params']({'serial_monitor_port': '/dev/ttyACM0'})
        with patch('os.stat', side_effect=FileNotFoundError):
            with self.assertRaises(RuntimeError):
                MODULE['monitor_params']({'serial_monitor_port': PORT})
        with patch('os.stat', return_value=SimpleNamespace(st_mode=stat.S_IFREG)):
            with self.assertRaises(ValueError):
                MODULE['monitor_params']({'serial_monitor_port': PORT})

    def test_jetson_has_no_command_port(self):
        settings = yaml.safe_load((ROOT / 'config/jetson/launch_params.yaml').read_text())
        with patch('os.stat', return_value=SimpleNamespace(st_mode=stat.S_IFCHR)):
            params = MODULE['monitor_params'](settings)
        (actual,) = evaluate_parameters(LaunchContext(), normalize_parameters([params]))
        self.assertEqual(actual['port_name'], '')
        self.assertEqual(actual['monitor_port'], settings['serial_monitor_port'])
        self.assertEqual(os.path.dirname(actual['monitor_port']), '/dev/serial/by-id')


if __name__ == '__main__':
    unittest.main()

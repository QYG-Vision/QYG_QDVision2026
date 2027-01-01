"""只构造启动描述和检查资源锁，不启动 ROS 组件或访问真实设备。"""

import asyncio
import errno
import os
from pathlib import Path
import runpy
import stat
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, call, patch
import uuid

from launch import LaunchContext
from launch_ros.utilities import evaluate_parameters, normalize_parameters
import yaml


ROOT = Path(__file__).resolve().parents[1]
MODULE = runpy.run_path(str(ROOT / 'launch' / 'bringup_SingleProcess.launch.py'))
PREVIEW = runpy.run_path(str(ROOT / 'launch' / 'preview_lan.py'))
PORT = '/dev/serial/by-id/test-device'


class PreviewStartup(unittest.IsolatedAsyncioTestCase):
    async def test_only_retries_unassigned_address_without_changing_binding(self):
        stopped = asyncio.Event()
        relay, server = Mock(), Mock()
        attempts = [OSError(errno.EADDRNOTAVAIL, 'address not ready'), server]
        with patch.object(asyncio, 'start_server', side_effect=attempts) as start, \
                patch.object(stopped, 'wait', side_effect=asyncio.TimeoutError):
            result = await PREVIEW['start_relay'](relay, '192.168.3.133', 8765, stopped)
        self.assertIs(result, server)
        self.assertEqual(start.await_args_list, [call(relay, '192.168.3.133', 8765, limit=65536)] * 2)

    async def test_port_conflict_is_reported_and_stop_interrupts_wait(self):
        stopped = asyncio.Event()
        with patch.object(asyncio, 'start_server', side_effect=OSError(errno.EADDRINUSE, 'in use')), \
                self.assertRaises(OSError):
            await PREVIEW['start_relay'](Mock(), '192.168.3.133', 8765, stopped)
        with patch.object(asyncio, 'start_server', side_effect=OSError(errno.EADDRNOTAVAIL, 'wait')):
            asyncio.get_running_loop().call_soon(stopped.set)
            result = await asyncio.wait_for(
                PREVIEW['start_relay'](Mock(), '192.168.3.133', 8765, stopped), timeout=1)
            self.assertIsNone(result)


class LaunchGuards(unittest.TestCase):
    def test_vehicle_diagnostics_are_read_only(self):
        launch = runpy.run_path(str(ROOT / 'launch' / 'camera_preview.launch.py'))
        start = launch['start_preview']
        context = LaunchContext()
        context.launch_configurations.update(with_camera='false', port='8765', viewer='')
        with patch.dict(start.__globals__, Node=Mock()) as scope:
            start(context, ROOT / 'config', {}, {})
            params = scope['Node'].call_args.kwargs['parameters']
        config = evaluate_parameters(context, normalize_parameters(params))[0]
        self.assertEqual(list(config['capabilities']), ['connectionGraph'])
        self.assertIn('^/armor_solver/solver_debug$', config['topic_whitelist'])
        self.assertIn('^/serial/armor_send_debug$', config['topic_whitelist'])

    def test_jetson_launch_requires_configured_device_and_uses_physical_driver(self):
        generate = MODULE['generate_launch_description']
        component = Mock(wraps=MODULE['ComposableNode'])
        settings = yaml.safe_load((ROOT / 'config/jetson/launch_params.yaml').read_text())
        port = settings['serial_port']
        real_stat = os.stat
        connected = False

        def device_stat(path, *args, **kwargs):
            if path != port:
                return real_stat(path, *args, **kwargs)
            if not connected:
                raise FileNotFoundError(path)
            return SimpleNamespace(st_mode=stat.S_IFCHR)

        with patch.dict(os.environ, RM_VISION_PROFILE='jetson', RM_VISION_FEEDBACK_ONLY=''), \
                patch.dict(generate.__globals__, ComposableNode=component), \
                patch('os.stat', side_effect=device_stat):
            with self.assertRaisesRegex(RuntimeError, '无法访问串口'):
                generate()
            component.reset_mock()
            connected = True
            generate()
        plugins = [call.kwargs['plugin'] for call in component.call_args_list]
        self.assertIn('hik_camera::HikCameraNode', plugins)
        self.assertIn('qd::serial_driver::SerialDriverNode', plugins)
        self.assertNotIn('qd::serial_driver::VirtualSerialNode', plugins)

    def test_container_failure_stops_launch_but_ctrl_c_is_clean(self):
        stop = MODULE['stop_on_container_exit']
        event = SimpleNamespace(returncode=-11)
        with self.assertRaisesRegex(RuntimeError, 'rm_container.*-11'):
            stop(event, SimpleNamespace(is_shutdown=False))
        self.assertEqual(stop(event, SimpleNamespace(is_shutdown=True)), [])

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
            MODULE['jetson_serial_params']({})
        with self.assertRaises(ValueError):
            MODULE['jetson_serial_params']({'serial_port': '/dev/ttyACM0', 'serial_monitor_only': False})
        with self.assertRaises(ValueError):
            MODULE['jetson_serial_params']({'serial_port': PORT, 'serial_monitor_only': 'false'})
        with patch('os.stat', side_effect=FileNotFoundError):
            with self.assertRaises(RuntimeError):
                MODULE['jetson_serial_params']({'serial_port': PORT, 'serial_monitor_only': False})
        with patch('os.stat', return_value=SimpleNamespace(st_mode=stat.S_IFREG)):
            with self.assertRaises(ValueError):
                MODULE['jetson_serial_params']({'serial_port': PORT, 'serial_monitor_only': False})

    def test_jetson_bidirectional_and_monitor_modes(self):
        settings = yaml.safe_load((ROOT / 'config/jetson/launch_params.yaml').read_text())
        with patch('os.stat', return_value=SimpleNamespace(st_mode=stat.S_IFCHR)):
            params = MODULE['jetson_serial_params'](settings)
            monitor_only_params = MODULE['jetson_serial_params'](
                {**settings, 'serial_monitor_only': True}
            )
            feedback_params = MODULE['jetson_serial_params'](settings, feedback_only=True)
            strict = MODULE['jetson_serial_params'](
                {**settings, 'serial_monitor_only': True}, feedback_only=True)
        (actual,) = evaluate_parameters(LaunchContext(), normalize_parameters([params]))
        self.assertFalse(settings['serial_monitor_only'])
        self.assertEqual(actual['port_name'], settings['serial_port'])
        self.assertEqual(actual['monitor_port'], '')
        self.assertEqual(os.path.dirname(actual['port_name']), '/dev/serial/by-id')

        (mon,) = evaluate_parameters(LaunchContext(), normalize_parameters([monitor_only_params]))
        self.assertEqual(mon['port_name'], '')
        self.assertEqual(mon['monitor_port'], settings['serial_port'])
        self.assertFalse(mon['publish_monitor_feedback'])
        self.assertFalse(strict['publish_monitor_feedback'])
        (rx,) = evaluate_parameters(LaunchContext(), normalize_parameters([feedback_params]))
        self.assertEqual(rx['port_name'], '')
        self.assertEqual(rx['monitor_port'], settings['serial_port'])
        self.assertTrue(rx['publish_monitor_feedback'])


if __name__ == '__main__':
    unittest.main()

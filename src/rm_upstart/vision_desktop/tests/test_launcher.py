"""桌面启动器离线回归，测试不依赖真实 Docker、串口和 ROS 节点。"""
from contextlib import redirect_stderr, redirect_stdout
import io
import os
from pathlib import Path
import shutil
import signal
import socket
import subprocess
import sys
import tempfile
import unittest
from unittest.mock import Mock, patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import container_session as guest
import desktop_entries as entries
import session


class DesktopEntries(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.root = Path(temp.name)
        self.login = self.root / 'autostart/qyg-vision-autostart.desktop'
        self.start = self.root / 'Desktop/启动自瞄.desktop'
        self.stop = self.root / 'Desktop/停止自瞄.desktop'

    def install(self, *args):
        with patch.object(sys, 'argv', ['install', *args]), \
                patch.dict(os.environ, XDG_CONFIG_HOME=str(self.root)), \
                patch.object(os, 'geteuid', return_value=1000), \
                patch.object(entries, 'HERE', self.root / '空 格 & 100%'), \
                patch.object(shutil, 'which', side_effect=lambda name: name != 'gio'), \
                patch.object(subprocess, 'check_output', return_value=str(self.start.parent)), \
                redirect_stdout(io.StringIO()), redirect_stderr(io.StringIO()):
            entries.main()

    def test_enable_reinstall_disable_remove(self):
        self.install()
        self.assertIn('Hidden=true', self.login.read_text())
        self.install('--enable')
        self.install()
        self.assertIn('Hidden=false', self.login.read_text())
        self.assertIn('X-GNOME-Autostart-enabled=true', self.login.read_text())
        self.assertIn('open_vision_terminal.sh', self.start.read_text())
        self.assertIn('100%%', self.start.read_text())
        self.assertIn('stop_vision.sh', self.stop.read_text())
        if shutil.which('desktop-file-validate'):
            subprocess.run(['desktop-file-validate', self.login, self.start, self.stop], check=True)
        self.install('--disable')
        self.assertIn('Hidden=true', self.login.read_text())
        self.assertTrue(os.access(self.start, os.X_OK) and os.access(self.stop, os.X_OK))
        self.install('--uninstall')
        self.assertFalse(any(p.exists() for p in (self.login, self.start, self.stop)))

    def test_boot_enables_user_service_and_disables_login(self):
        self.install('--enable')
        with patch.object(subprocess, 'run') as run:
            self.install('--boot')
        unit = self.root / 'systemd/user' / entries.SERVICE
        content = unit.read_text()
        self.assertIn('WantedBy=default.target', content)
        self.assertIn('空 格 & 100%%/run_vision_session.sh" --boot', content)
        self.assertIn('KillMode=mixed', content)
        self.assertIn('Hidden=true', self.login.read_text())
        self.assertIn('X-GNOME-Autostart-enabled=false', self.login.read_text())
        run.assert_any_call(['loginctl', 'enable-linger'], check=True)
        run.assert_any_call(['systemctl', '--user', 'enable', entries.SERVICE], check=True)
        wants = unit.parent / 'default.target.wants'
        wants.mkdir()
        (wants / unit.name).symlink_to(unit)
        with self.assertRaises(SystemExit):
            self.install('--enable')
        self.assertIn('Hidden=true', self.login.read_text())
        with patch.object(subprocess, 'run') as run:
            self.install('--disable')
            run.assert_called_once_with(['systemctl', '--user', 'disable', entries.SERVICE],
                                        check=True)
            self.assertTrue(unit.exists())
            self.install('--uninstall')
            run.assert_any_call(['systemctl', '--user', 'disable', '--now', entries.SERVICE],
                                check=True)
            self.assertFalse(unit.exists())

    def test_boot_will_not_overwrite_other_unit(self):
        unit = self.root / 'systemd/user' / entries.SERVICE
        unit.parent.mkdir(parents=True)
        unit.write_text('user service')
        with patch.object(subprocess, 'run') as run, self.assertRaises(RuntimeError):
            self.install('--boot')
        self.assertEqual(unit.read_text(), 'user service')
        run.assert_not_called()
        with patch.object(subprocess, 'run') as run:
            self.install('--uninstall')
            run.assert_not_called()
            self.assertEqual(unit.read_text(), 'user service')

    def test_other_entries_and_symlinks_are_protected(self):
        self.stop.parent.mkdir()
        self.stop.write_text('existing')
        for action in ('--enable', '--uninstall'):
            with self.assertRaises(SystemExit):
                self.install(action)
        self.assertEqual(self.stop.read_text(), 'existing')
        self.assertFalse(self.start.exists())
        self.stop.unlink()
        self.stop.symlink_to(self.root / 'other')
        with self.assertRaises(SystemExit):
            self.install('--enable')
        self.assertFalse((self.root / 'other').exists())


class Launcher(unittest.TestCase):
    def test_boot_option_is_only_forwarded_for_service(self):
        with patch.object(session, 'prepare_container', return_value='container'), \
                patch.object(subprocess, 'Popen') as launch:
            launch.return_value.poll.return_value = 0
            for boot in (True, False):
                session.run_session(lambda _: False, False, boot=boot)
                cmd = launch.call_args.args[0]
                self.assertEqual('--boot' in cmd, boot)
                self.assertNotIn('RM_VISION_FEEDBACK_ONLY=1', cmd)

    def test_boot_wait_for_camera_can_be_cancelled(self):
        with patch.object(guest, 'hik_camera_ready', return_value=False), \
                patch.object(subprocess, 'Popen') as launch:
            host = Mock()
            host.alive.side_effect = [True, False]
            port = Mock()
            port.is_char_device.return_value = True
            self.assertEqual(guest.supervise(port, host, boot=True, camera=True), 0)
            launch.assert_not_called()

    def test_boot_never_times_out_or_starts_without_port(self):
        host = Mock()
        host.alive.side_effect = [True] * 200 + [False]
        port = Mock()
        port.is_char_device.return_value = False
        with redirect_stdout(io.StringIO()) as log, \
                patch.object(guest.time, 'monotonic', side_effect=AssertionError('不应设置超时')), \
                patch.object(guest, 'hik_camera_ready') as camera, \
                patch.object(subprocess, 'Popen') as launch:
            self.assertEqual(guest.supervise(port, host, boot=True, camera=True), 0)
            self.assertEqual(port.is_char_device.call_count, 200)
            self.assertEqual(log.getvalue().count('正在等待串口'), 1)
            camera.assert_not_called()
            launch.assert_not_called()

    def test_boot_rechecks_port_while_waiting_for_camera_then_launches_once(self):
        host = Mock()
        host.alive.side_effect = [True] * 4
        port = Mock()
        # 等相机期间电控短暂离线，只有两者同时就绪才能启动。
        port.is_char_device.side_effect = [False, True, False, True]
        child = Mock(returncode=0)
        child.poll.return_value = 0
        with patch.object(guest, 'stop_group'), \
                patch.object(guest, 'hik_camera_ready', side_effect=[False, True]), \
                patch.object(subprocess, 'Popen', return_value=child) as launch:
            self.assertEqual(guest.supervise(port, host, boot=True, camera=True), 0)
            self.assertEqual(port.is_char_device.call_count, 4)
            launch.assert_called_once_with(guest.LAUNCH, start_new_session=True,
                                           stdin=subprocess.DEVNULL)

    def test_boot_reports_port_loss_for_systemd_restart(self):
        host = Mock()
        host.alive.side_effect = [True, True]
        port = Mock()
        port.is_char_device.side_effect = [True, False]
        child = Mock(pid=1234, returncode=0)
        child.poll.return_value = None
        with patch.object(guest, 'stop_group') as stop_group, \
                patch.object(subprocess, 'Popen', return_value=child) as launch:
            self.assertEqual(guest.supervise(port, host, boot=True), 1)
            launch.assert_called_once_with(guest.LAUNCH, start_new_session=True,
                                           stdin=subprocess.DEVNULL)
            stop_group.assert_called_once_with(child)

    def test_boot_does_not_run_replay_or_virtual_configuration(self):
        with patch.object(subprocess, 'Popen') as launch:
            with self.assertRaisesRegex(RuntimeError, '真实串口'):
                guest.supervise(None, Mock(), boot=True)
            launch.assert_not_called()

    def test_manual_launch_preserves_timeout(self):
        host = Mock()
        host.alive.side_effect = [True, True]
        port = Mock()
        port.is_char_device.return_value = False
        with patch.object(guest.time, 'monotonic', side_effect=[0, 29, 30]), \
                patch.object(subprocess, 'Popen') as launch:
            with self.assertRaisesRegex(RuntimeError, '未检测到'):
                guest.supervise(port, host)
            launch.assert_not_called()

    def test_feedback_only_is_per_session(self):
        with patch.object(session, 'prepare_container', return_value='container'), \
                patch.object(subprocess, 'Popen') as launch:
            launch.return_value.poll.return_value = 0
            for enabled in (True, False):
                session.run_session(lambda _: False, False, feedback_only=enabled)
                command = launch.call_args.args[0]
                self.assertEqual('RM_VISION_FEEDBACK_ONLY=1' in command, enabled)
                self.assertEqual('-e' in command, enabled)

    def test_connection_without_stop_request_is_ignored(self):
        with tempfile.TemporaryDirectory() as folder, \
                socket.socket(socket.AF_UNIX) as server:
            address = str(Path(folder) / 'stop.sock')
            server.bind(address)
            server.listen(1)
            for request in (b'', b'ping', b'stop'):
                with socket.socket(socket.AF_UNIX) as client:
                    client.connect(address)
                    client.sendall(request)
                self.assertEqual(session.receive_stop(server, 0.2), request == b'stop')

    def test_reuse_only_matching_jetson_workspace(self):
        info = {'Mounts': [{'Source': str(session.ROOT), 'Destination': '/ros_ws'}],
                'Config': {'Env': ['RM_VISION_PROFILE=jetson'], 'Cmd': ['bash']}}
        session.check_workspace(info)
        with patch.dict(info['Config'], Env=[]), self.assertRaises(RuntimeError):
            session.check_workspace(info)
        with patch.dict(info['Config'], Cmd=['bash', 'rm_watch_dog.sh']), \
                self.assertRaises(RuntimeError):
            session.check_workspace(info)
        with patch.dict(info['Mounts'][0], Source='/some/other/repository'), \
                self.assertRaises(RuntimeError):
            session.check_workspace(info)

    def test_active_legacy_service_prevents_docker_access(self):
        with patch.object(subprocess, 'run', return_value=Mock(returncode=0)) as run, \
                self.assertRaises(RuntimeError):
            session.prepare_container(lambda _: False, False)
        self.assertEqual(run.call_count, 1)
        self.assertIn('rm.service', run.call_args.args[0])
        self.assertIn('rm_vision.service', run.call_args.args[0])

    def test_check_mode_never_starts_a_stopped_container(self):
        info = '[{"Id":"test","State":{"Running":false}}]'
        results = [Mock(returncode=3), Mock(returncode=0), Mock(returncode=0, stdout=info)]
        with patch.object(subprocess, 'run', side_effect=results) as run, \
                patch.object(session, 'check_workspace'), self.assertRaises(RuntimeError):
            session.prepare_container(lambda _: False, True)
        self.assertEqual(run.call_count, 3)

    def test_stop_while_waiting_for_port_never_launches(self):
        port = Mock()
        port.is_char_device.return_value = False
        host = Mock()
        host.alive.return_value = False
        with patch.object(subprocess, 'Popen') as launch:
            self.assertEqual(guest.supervise(port, host), 0)
            launch.assert_not_called()

    def test_dead_host_releases_session(self):
        link = guest.HostConnection()
        link.last -= 11
        with patch.object(guest.select, 'select', return_value=([], [], [])):
            self.assertFalse(link.alive())

    def test_stop_targets_child_process_group_only(self):
        host = Mock()
        host.alive.side_effect = [True, False]
        child = Mock(pid=4567)
        child.poll.return_value = None
        with patch.object(subprocess, 'Popen', return_value=child) as launch, \
                patch.object(os, 'killpg', side_effect=ProcessLookupError) as send:
            self.assertEqual(guest.supervise(None, host), 0)
            launch.assert_called_once_with(guest.LAUNCH, start_new_session=True,
                                           stdin=subprocess.DEVNULL)
            send.assert_called_once_with(child.pid, signal.SIGINT)


if __name__ == '__main__':
    unittest.main()

"""仅用伪终端和独立 ROS 域验证步兵反馈的时间戳。"""

import os
from pathlib import Path
import pty
import select
import signal
import struct
import subprocess
import time

import pytest
import rclpy
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from rm_interfaces.msg import GimbalCmd, SerialReceiveData, SerialSendDebug
from tf2_msgs.msg import TFMessage


@pytest.mark.parametrize('wire_format,half_wrap_gap,expected_ns,jump,feedback_only', [
    ('qd24-a5-5a-us', 250, 500_000, 500000, False),
    ('qd24-a5-5a', 2, 4_000_000, 50000, False),
    ('qd24-a5-5a-us', 250, 500_000, 500000, True),
])
def test_infantry_feedback_time(
        tmp_path, monkeypatch, wire_format, half_wrap_gap, expected_ns, jump, feedback_only):
    """检查完整步兵帧经串口节点发布后的反馈与 TF 时间。"""
    build = Path(os.environ['SERIAL_TEST_BUILD'])
    monkeypatch.setenv('ROS_DOMAIN_ID', '94')
    monkeypatch.setenv('ROS_LOCALHOST_ONLY', '1')
    monkeypatch.setenv('ROS_LOG_DIR', str(tmp_path))
    env = os.environ.copy()
    env['LD_LIBRARY_PATH'] = str(build) + ':' + env.get('LD_LIBRARY_PATH', '')
    rclpy.init()
    node = rclpy.create_node('feedback_time_test')
    feedback, transforms, rectified = [], [], []

    def collect_tf(msg):
        transforms.extend(t for t in msg.transforms if t.child_frame_id == 'gimbal_link')
        rectified.extend(t for t in msg.transforms if t.child_frame_id == 'odom_rectify')

    node.create_subscription(
        SerialReceiveData, '/serial/receive', feedback.append, qos_profile_sensor_data)
    node.create_subscription(TFMessage, '/tf', collect_tf, qos_profile_sensor_data)
    master, slave = pty.openpty()
    proc = None
    log = tmp_path / 'serial.log'

    def wait_for(condition):
        deadline = time.monotonic() + 8
        while not condition():
            assert proc.poll() is None and time.monotonic() < deadline, log.read_text()
            rclpy.spin_once(node, timeout_sec=0.05)

    def send_frame(tick):
        # 独立构造大端帧，偏移 18 是 MCU 原始计数，偏移 22 为预留字节。
        packet = struct.pack('>BBffffIBB', 0xa5, 0, -0.125, 0.25, 1.0, 0., tick, 0, 0x5a)
        assert os.write(master, packet) == 24

    def sample(tick):
        count = len(feedback)
        send_frame(tick)
        wait_for(lambda: min(len(feedback), len(transforms), len(rectified)) > count)
        msg = feedback[count]
        assert msg.mcu_timestamp == tick
        assert (msg.roll, msg.pitch, msg.yaw) == (-0.125, 0.25, 1.0)
        assert transforms[count].header.stamp == msg.header.stamp == rectified[count].header.stamp
        return Time.from_msg(msg.header.stamp).nanoseconds

    try:
        port_params = ['-p', 'port_name:=' + os.ttyname(slave)]
        if feedback_only:
            port_params = ['-p', 'monitor_port:=' + os.ttyname(slave),
                           '-p', 'port_name:=' + str(tmp_path / 'unused'),
                           '-p', 'publish_monitor_feedback:=true']
        with log.open('w') as output:
            proc = subprocess.Popen([
                str(build / 'rm_serial_driver_node'), '--ros-args',
                *port_params, '-p', 'protocol:=infantry',
                '-p', 'wire_format:=' + wire_format, '-p', 'baud_rate:=921600',
                '-p', 'timestamp_offset:=0.025',
            ], cwd=tmp_path, env=env, stdout=output, stderr=subprocess.STDOUT)
        wait_for(lambda: node.count_publishers('/serial/receive') and node.count_publishers('/tf'))

        # ROS 图发现发布者时，尽力交付的订阅可能还没收到首包。
        # 只用零计数握手，等两个话题收到同一份快照再测试非零时间戳。
        deadline = time.monotonic() + 8
        before = time.time_ns()
        while True:
            send_frame(0)
            end = time.monotonic() + 0.3
            while time.monotonic() < end:
                rclpy.spin_once(node, timeout_sec=0.02)
                if (feedback and transforms and rectified
                        and feedback[-1].header.stamp == transforms[-1].header.stamp
                        and feedback[-1].header.stamp == rectified[-1].header.stamp):
                    break
            else:
                assert time.monotonic() < deadline, (
                    len(feedback), len(transforms), log.read_text())
                continue
            assert feedback[-1].mcu_timestamp == 0
            zero = Time.from_msg(feedback[-1].header.stamp).nanoseconds
            assert before <= zero <= time.time_ns()
            break
        feedback.clear()
        transforms.clear()
        rectified.clear()
        before = time.time_ns()
        before_wrap = (1 << 32) - half_wrap_gap
        first = sample(before_wrap)
        assert before <= first - 25_000_000 <= time.time_ns()
        time.sleep(0.02)
        assert sample(before_wrap) == first
        # 回绕中途的零值使用接收时间，不重置前一非零计数的映射。
        before = time.time_ns()
        assert before <= sample(0) <= time.time_ns()
        # 计数跨过 0，分别还原微秒固件的 500 us 和旧固件的 4 ms，允许浮点舍入误差。
        assert abs(sample(half_wrap_gap) - first - expected_ns) <= 1000
        if wire_format == 'qd24-a5-5a-us':
            assert abs(sample(half_wrap_gap + 1000) - first - 1_500_000) <= 1000
        # 大幅跳变不允许影响后续同步，本次使用接收时间且不加固定偏移。
        before = time.time_ns()
        assert before <= sample(jump) <= time.time_ns()
        sample(jump + 5)
        # 前两个倒退包不得更新 TF，连续第三个倒退包重建同步。
        send_frame(1)
        send_frame(2)
        before = time.time_ns()
        restarted = sample(3)
        assert before <= restarted - 25_000_000 <= time.time_ns()
        if feedback_only:
            assert node.count_subscribers('/armor_solver/cmd_gimbal') == 0
            assert node.count_subscribers('/rune_solver/cmd_gimbal') == 0
            assert node.count_publishers('/serial/armor_send_debug') == 0
            assert not select.select([master], [], [], 0.1)[0]
        elif wire_format == 'qd24-a5-5a-us':
            # 只写伪终端，检查延迟沿用指令时间戳，打符和无目标帧不混入自瞄统计。
            samples = []
            node.create_subscription(SerialSendDebug, '/serial/armor_send_debug',
                                     samples.append, qos_profile_sensor_data)
            armor = node.create_publisher(GimbalCmd, '/armor_solver/cmd_gimbal',
                                          qos_profile_sensor_data)
            rune = node.create_publisher(GimbalCmd, '/rune_solver/cmd_gimbal',
                                         qos_profile_sensor_data)
            wait_for(lambda: armor.get_subscription_count() and rune.get_subscription_count()
                     and node.count_publishers('/serial/armor_send_debug'))

            def write_command(publisher, distance):
                cmd = GimbalCmd()
                cmd.id = '1'
                cmd.distance = distance
                cmd.header.stamp = node.get_clock().now().to_msg()
                publisher.publish(cmd)
                wait_for(lambda: select.select([master], [], [], 0)[0])
                assert len(os.read(master, 24)) == 24

            write_command(rune, 1.0)
            write_command(armor, -1.0)
            rclpy.spin_once(node, timeout_sec=0.15)
            assert not samples
            write_command(armor, 1.0)
            wait_for(lambda: samples)
            result = samples[0]
            start = Time.from_msg(result.header.stamp).nanoseconds
            end = Time.from_msg(result.write_return_stamp).nanoseconds
            assert end >= start > 0
            assert result.predict_to_send_ms == pytest.approx((end - start) / 1e6)
    finally:
        if proc is not None and proc.poll() is None:
            proc.send_signal(signal.SIGINT)
            try:
                proc.wait(timeout=5)
            except subprocess.TimeoutExpired:
                proc.kill()
                proc.wait()
                raise
        os.close(master)
        os.close(slave)
        node.destroy_node()
        rclpy.shutdown()

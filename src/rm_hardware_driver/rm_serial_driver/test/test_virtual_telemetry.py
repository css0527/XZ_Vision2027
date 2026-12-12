import os
from pathlib import Path
import subprocess
import time
from uuid import uuid4

from ament_index_python.resources import get_resource
import pytest
import rclpy
from rm_interfaces.msg import SerialReceiveData


def test_virtual_telemetry(tmp_path, monkeypatch):
    """验证新组件连续发布模拟姿态，不访问串口设备。"""
    monkeypatch.setenv('ROS_LOCALHOST_ONLY', '1')
    monkeypatch.setenv('ROS_LOG_DIR', str(tmp_path / 'ros-log'))
    registry, prefix = get_resource('rclcpp_components', 'rm_serial_driver')
    plugins = {line.partition(';')[0] for line in registry.splitlines()}
    assert plugins == {'fyt::serial_driver::VirtualSerialNode'}, registry
    if 'SERIAL_TEST_PREFIX' in os.environ:
        assert Path(prefix).resolve() == Path(os.environ['SERIAL_TEST_PREFIX']).resolve()

    namespace = f'/test_serial_{uuid4().hex}'
    executable = Path(prefix) / 'lib/rm_serial_driver/virtual_serial_node'
    stamps = []

    def receive(msg):
        assert msg.header.frame_id == 'odom'
        assert (msg.roll, msg.pitch, msg.yaw) == pytest.approx((0.25, 1.34, -0.67))
        stamps.append((msg.header.stamp.sec, msg.header.stamp.nanosec))

    rclpy.init()
    node = rclpy.create_node('observer', namespace=namespace)
    try:
        node.create_subscription(SerialReceiveData, 'serial/receive', receive, 10)
        with subprocess.Popen([
            str(executable), '--ros-args', '-r', f'__ns:={namespace}',
            '-p', 'roll:=0.25', '-p', 'pitch:=1.34', '-p', 'yaw:=-0.67',
        ], cwd=tmp_path, env={**os.environ, 'HOME': str(tmp_path)}) as driver:
            try:
                deadline = time.monotonic() + 10
                while len(stamps) < 20 and time.monotonic() < deadline:
                    assert driver.poll() is None, '虚拟节点提前退出'
                    rclpy.spin_once(node, timeout_sec=0.1)
                assert len(stamps) == 20, f'仅收到 {len(stamps)} 条模拟遥测'
                assert all(a < b for a, b in zip(stamps, stamps[1:]))
            finally:
                driver.terminate()
                try:
                    driver.wait(timeout=3)
                except subprocess.TimeoutExpired:
                    driver.kill()
    finally:
        node.destroy_node()
        rclpy.shutdown()

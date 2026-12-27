# Copyright 2026 Thornbots
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.
"""The capture stamp survives the real selector, tracker, manager, relay and bridge."""

import os
from pathlib import Path
import pty
import signal
import struct
import subprocess
import tempfile
import time

from ament_index_python.packages import get_package_prefix
from dji_serial_bridge.msg import PanelDetection, PanelDetectionArray, TargetState
import rclpy
from rclpy.duration import Duration
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time

CAMERA_LATENCY_NS = 30_000_000
PIPELINE_DELAY_NS = 80_000_000  # stamp to selector input


def ns(stamp):
    return Time.from_msg(stamp).nanoseconds


def target_state_payloads(data):
    payloads, offset = [], 0
    while offset + 7 <= len(data):
        assert data[offset] == 0xa5
        length, = struct.unpack_from('<H', data, offset + 1)
        if offset + length + 9 > len(data):
            break
        if struct.unpack_from('<H', data, offset + 5)[0] == 7:
            payloads.append(bytes(data[offset + 7:offset + 7 + length]))
        offset += length + 9
    return payloads


def test_capture_stamp_reaches_the_wire():
    rclpy.init()
    node = rclpy.create_node('capture_stamp_ros_test')
    master, slave = pty.openpty()
    os.set_blocking(master, False)
    processes, panels, raw, relayed, sent = [], [], [], [], set()
    data = bytearray()
    source = node.create_publisher(PanelDetectionArray, '/cv/panel_detections', 10)
    subscriptions = [
        node.create_subscription(PanelDetectionArray, '/cv/robot_panels', panels.append, 10),
        node.create_subscription(TargetState, '/cv/tracker/target_state', raw.append, 10),
        node.create_subscription(TargetState, '/dji_serial_bridge/target_state',
                                 relayed.append, qos_profile_sensor_data)]

    def publish():
        frame = PanelDetectionArray()
        stamp = node.get_clock().now() - Duration(nanoseconds=PIPELINE_DELAY_NS)
        frame.header.stamp = stamp.to_msg()
        frame.header.frame_id = 'odom'  # identity TF: only stamps are under test
        panel = PanelDetection()
        panel.header = frame.header
        panel.center.x = 3.0
        panel.confidence = 0.9
        frame.detections = [panel]
        sent.add(stamp.nanoseconds)
        source.publish(frame)

    with tempfile.TemporaryFile(mode='w+') as log:
        def start(package, name, *params):
            command = [str(Path(get_package_prefix(package)) / 'lib' / package / name),
                       '--ros-args']
            for param in params:
                command += ['-p', param]
            processes.append(subprocess.Popen(command, stdout=log, stderr=subprocess.STDOUT,
                                              start_new_session=True))

        try:
            start('dji_serial_bridge', 'dji_serial_bridge_node',
                  f'device:={os.ttyname(slave)}', 'diag_interval_s:=0', 'debug_log:=false')
            start('thornbots_pkg', 'mcb_relay')
            start('thornbots_pkg', 'target_manager')
            start('thornbots_pkg', 'target_tracker',
                  f'camera_latency_s:={CAMERA_LATENCY_NS * 1e-9}')
            start('thornbots_pkg', 'target_selector')
            deadline = time.monotonic() + 15.0
            due = 0.0
            wire = []
            while time.monotonic() < deadline and not (panels and raw and relayed and
                                                       len(wire) >= 3):
                if time.monotonic() >= due:
                    publish()
                    due = time.monotonic() + 0.02
                rclpy.spin_once(node, timeout_sec=0.005)
                try:
                    data.extend(os.read(master, 8192))
                except BlockingIOError:
                    pass
                wire = [p for p in target_state_payloads(data) if p[79] & 0x01]
                if any(p.poll() is not None for p in processes):
                    break
            if not (panels and raw and relayed and len(wire) >= 3):
                log.seek(0)
                raise AssertionError(log.read() + f'\nPTY bytes={data.hex()}')

            for frame in panels:
                assert ns(frame.header.stamp) in sent
                assert all(d.header.stamp == frame.header.stamp for d in frame.detections)
            for state in raw + [m for m in relayed if m.valid]:
                assert ns(state.input_stamp) in sent
                assert ns(state.detection_stamp) == ns(state.input_stamp) - CAMERA_LATENCY_NS
                # The state is predicted to publish time, never passed off as the capture.
                assert ns(state.header.stamp) >= ns(state.input_stamp) + PIPELINE_DELAY_NS
            for payload in wire:
                state_age_ms, detection_age_ms = struct.unpack_from('<HH', payload, 72)
                # Both ages share one write time; each is rounded to 1 ms.
                assert detection_age_ms - state_age_ms >= (
                    PIPELINE_DELAY_NS + CAMERA_LATENCY_NS) / 1e6 - 1
        finally:
            for process in reversed(processes):
                if process.poll() is None:
                    os.killpg(process.pid, signal.SIGINT)
            for process in reversed(processes):
                try:
                    process.wait(timeout=5)
                except subprocess.TimeoutExpired:
                    os.killpg(process.pid, signal.SIGKILL)
                    process.wait(timeout=5)
            os.close(master)
            os.close(slave)
            del subscriptions
            node.destroy_node()
            rclpy.shutdown()

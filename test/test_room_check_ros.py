# Copyright 2026 Thornbots
#
# This program is free software: you can redistribute it and/or modify
# it under the terms of the GNU General Public License as published by
# the Free Software Foundation, either version 3 of the License, or
# (at your option) any later version.
#
# This program is distributed in the hope that it will be useful,
# but WITHOUT ANY WARRANTY; without even the implied warranty of
# MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
# GNU General Public License for more details.
#
# You should have received a copy of the GNU General Public License
# along with this program.  If not, see <https://www.gnu.org/licenses/>.
from pathlib import Path
import subprocess
import tempfile
import time
import uuid

from ament_index_python.packages import get_package_prefix
from dji_serial_bridge.msg import ArmorKeypointsArray, CVTarget, TargetState
import pytest
import rclpy
from rclpy.qos import qos_profile_sensor_data
from vision_msgs.msg import Detection2DArray


@pytest.mark.parametrize('message_type,topic', [
    (Detection2DArray, '/detections_output'),
    (ArmorKeypointsArray, '/cv/armor_keypoints')])
def test_empty_detector_frames_then_stop(message_type, topic):
    rclpy.init()
    node = rclpy.create_node('room_check_ros_test')
    # Other packages' tests publish these topics on the same domain under colcon test.
    private = f'/room_check_test_{uuid.uuid4().hex}'
    detector = node.create_publisher(message_type, private + topic, qos_profile_sensor_data)
    states = node.create_publisher(
        TargetState, private + '/cv/target_state', qos_profile_sensor_data)
    looks = node.create_publisher(CVTarget, private + '/cv/target', qos_profile_sensor_data)
    tracked = node.create_publisher(
        TargetState, private + '/cv/tracker/target_state', qos_profile_sensor_data)
    executable = Path(get_package_prefix('thornbots_pkg')) / 'lib/thornbots_pkg/room_check'
    with tempfile.TemporaryDirectory() as evidence:
        command = [str(executable), '--ros-args']
        for param in ('camera:=true', 'stale_cv:=true', 'warmup_s:=1.0',
                      'duration_s:=5.0', f'output_dir:={evidence}'):
            command += ['-p', param]
        for name in ('/detections_output', '/cv/armor_keypoints', '/cv/target_state',
                     '/cv/target', '/cv/tracker/target_state'):
            command += ['-r', f'{name}:={private}{name}']
        process = subprocess.Popen(command, stdout=subprocess.PIPE, text=True)
        try:
            deadline = time.monotonic() + 10
            while not detector.get_subscription_count():
                assert time.monotonic() < deadline and process.poll() is None
                time.sleep(.02)
            started = tick = time.monotonic()
            frames, cleared = 0, False
            while process.poll() is None:
                assert time.monotonic() < started + 20
                stamp = node.get_clock().now().to_msg()
                if time.monotonic() - started < 3.5:
                    frame, state = message_type(), TargetState(valid=True)
                    frame.header.stamp = state.header.stamp = state.input_stamp = stamp
                    detector.publish(frame)
                    tracked.publish(state)
                    if frames % 12 == 0:  # a parked target: the manager only refreshes at 5 Hz
                        states.publish(state)
                    frames += 1
                elif time.monotonic() - started >= 4.2:
                    if not cleared:
                        clear = TargetState(clear=True)
                        clear.header.stamp = stamp
                        states.publish(clear)
                        cleared = True
                    look = CVTarget()
                    look.header.stamp = stamp
                    looks.publish(look)
                tick += 1 / 60
                time.sleep(max(0, tick - time.monotonic()))
            output = process.communicate()[0]
        finally:
            if process.poll() is None:
                process.kill()
                process.wait(timeout=5)
            node.destroy_node()
            rclpy.shutdown()
    lines = output.splitlines()
    fps = next(line for line in lines if 'YOLO delivered fps' in line)
    assert fps.startswith('FAIL') and 'Hz; max gap' in fps, output
    assert float(fps.split(': ', 1)[1].split()[0]) > 20, output
    latency = next(line for line in lines if 'capture->state latency' in line)
    assert latency.startswith('PASS'), output
    stale = next(line for line in lines if 'stale CV' in line)
    assert stale.startswith('INFO') and 'PASS (diagnostic only)' in stale, output

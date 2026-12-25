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
"""The real mmm node against fake MCB, sensors, TF, SLAM reset and save service."""

import math
from pathlib import Path
import signal
import subprocess
import tempfile
import time

from ament_index_python.packages import get_package_prefix
from dji_serial_bridge.msg import Ping
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
import rclpy
from sensor_msgs.msg import JointState, LaserScan
from sentry_localization.srv import SaveMap
from slam_toolbox.srv import Reset
from tf2_msgs.msg import TFMessage


def test_rejected_ready_save_leaves_earlier_directories_alone():
    rclpy.init()
    node = rclpy.create_node('mmm_ros_test')
    received, saved = [], []
    scanning = [True]
    mcb = node.create_publisher(Ping, '/dji_serial_bridge/ping_from_mcb', 10)
    node.create_subscription(Ping, '/dji_serial_bridge/ping_to_mcb',
                             lambda m: received.append(m.number), 10)
    odom = node.create_publisher(Odometry, '/odom', 10)
    joints = node.create_publisher(JointState, '/joint_states', 10)
    scan = node.create_publisher(LaserScan, '/scan', 10)
    tf = node.create_publisher(TFMessage, '/tf', 100)

    def save(request, response):
        directory = Path(request.directory)
        directory.mkdir()
        (directory / 'map.yaml').write_text('{}')
        saved.append(directory)
        response.success = True
        return response

    node.create_service(Reset, '/slam_toolbox/reset',
                        lambda _, response: response)
    save_service = node.create_service(SaveMap, '/map_autosaver/save_now', save)

    def publish_inputs():
        stamp = node.get_clock().now().to_msg()
        transform = TransformStamped()
        transform.header.stamp = stamp
        transform.header.frame_id = 'map'
        transform.child_frame_id = 'root'
        transform.transform.rotation.w = 1.0
        tf.publish(TFMessage(transforms=[transform]))
        message = Odometry()
        message.header.stamp = stamp
        odom.publish(message)
        state = JointState(name=['chassis_yaw'], position=[math.pi / 2])
        state.header.stamp = stamp
        joints.publish(state)
        if scanning[0]:
            step = 2 * math.pi / 360
            sweep = LaserScan(angle_min=-math.pi, angle_max=-math.pi + 359 * step,
                              angle_increment=step, ranges=[1.0] * 360)
            sweep.header.stamp = stamp
            scan.publish(sweep)

    with tempfile.TemporaryDirectory() as maps, tempfile.TemporaryFile(mode='w+') as log:
        executable = Path(get_package_prefix('thornbots_pkg')) / 'lib' / 'thornbots_pkg' / 'mmm'
        process = subprocess.Popen(
            [str(executable), '--ros-args', '-p', 'room:=true', '-p', f'map_save_dir:={maps}'],
            stdout=log, stderr=subprocess.STDOUT, start_new_session=True)

        def output():
            log.seek(0)
            return log.read()

        def wait(predicate, seconds=10.0):
            deadline = time.monotonic() + seconds
            published = 0.0
            while time.monotonic() < deadline and process.poll() is None:
                if time.monotonic() - published >= 0.05:
                    publish_inputs()
                    published = time.monotonic()
                rclpy.spin_once(node, timeout_sec=0.005)
                if predicate():
                    return
            raise AssertionError(output() + f'\nPINGs={received} saved={saved}')

        def press(number):
            mcb.publish(Ping(number=number))

        def pause(seconds):
            end = time.monotonic() + seconds
            wait(lambda: time.monotonic() >= end, seconds + 1.0)

        def ready():
            received.clear()
            press(1)
            wait(lambda: 2 in received, 20.0)

        def reject_ready_save(expected_failures):
            press(3)
            wait(lambda: output().count('MMM SAVE FAILED') == expected_failures)
            pause(0.2)

        try:
            wait(lambda: mcb.get_subscription_count() == 1)
            # A save before the 2 is acknowledged is incomplete.
            ready()
            press(3)
            wait(lambda: 'MMM SAVE COMPLETE' in output())
            incomplete = saved[-1]
            press(2)
            pause(5.2)  # the MCB's next save request is outside the 5 s receive window

            # Parked, but the scan is stale when the Ready save starts.
            scanning[0] = False
            pause(0.8)
            reject_ready_save(1)
            assert incomplete.is_dir(), output()
            assert not (incomplete / 'save.json').exists()
            assert not list(incomplete.parent.glob('incomplete-failed-*'))

            # A validated snapshot, then a new session whose save service is missing.
            scanning[0] = True
            ready()
            press(2)
            pause(5.2)
            press(3)
            wait(lambda: output().count('MMM SAVE COMPLETE') == 2)
            snapshot = saved[-1].parent / 'snapshot'
            assert (snapshot / 'save.json').read_text() == '{"validated":true}\n'

            ready()
            press(2)
            node.destroy_service(save_service)
            pause(5.2)
            reject_ready_save(2)
            assert snapshot.is_dir(), output()
            assert (snapshot / 'save.json').read_text() == '{"validated":true}\n'
            assert not list(Path(maps).glob('mmm-*/incomplete-failed-*'))
        finally:
            process.send_signal(signal.SIGINT)
            try:
                process.wait(timeout=5)
            except subprocess.TimeoutExpired:
                process.kill()
                process.wait()
            node.destroy_node()
            rclpy.shutdown()

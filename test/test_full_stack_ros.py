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
"""
The boot service's two launches on an Orin, timed from picture to target.

Only the camera, lidar and MCB are stand-ins. Run it with README.md, "Full-stack frame time".
"""
import json
import math
import multiprocessing
import os
from pathlib import Path
import pty
import signal
import struct
import subprocess
import time
import tty

from ament_index_python.packages import get_package_share_directory
import pytest

ENGINE = os.environ.get('FULL_STACK_ENGINE', '')
NETWORK = os.environ.get('FULL_STACK_NETWORK', '960x544')
MEASURE_S = float(os.environ.get('FULL_STACK_MEASURE_S', '60'))
REPORT = os.environ.get('FULL_STACK_REPORT', '')
FRAME_MS = 1000.0 / 60.0
HERE = Path(__file__).parent / 'full_stack'
PER_PICTURE = ('1 keypoints', '2 depth', '3 selector', '4 tracker')

pytestmark = pytest.mark.skipif(
    not ENGINE, reason='needs an Orin: set FULL_STACK_ENGINE to a TensorRT plan')

# auto.launch.py has no argument for the MCB's serial device, and without a lidar its driver would
# restart every 2 s, a load the robot doesn't have.
AUTO = """
from importlib.machinery import SourceFileLoader
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.conditions import UnlessCondition
from launch_ros.actions import Node, SetParameter


def node(**options):
    if options['executable'] == 'sllidar_node':
        options['condition'] = UnlessCondition('true')
    return Node(**options)


def generate_launch_description():
    path = get_package_share_directory('thornbots_pkg') + '/launch/auto.launch.py'
    stack = SourceFileLoader('auto_launch', path).load_module()
    stack.Node = node
    return LaunchDescription([
        SetParameter('device', '{device}'),
        *stack.generate_launch_description().entities])
"""


def crc(data, polynomial, value):
    for byte in data:
        value ^= byte
        for _ in range(8):
            value = (value >> 1) ^ (polynomial if value & 1 else 0)
    return value


def frame(kind, payload):
    head = struct.pack('<BHB', 0xa5, len(payload), 0)
    body = head + bytes([crc(head, 0x8c, 0xff)]) + struct.pack('<H', kind) + payload
    return body + struct.pack('<H', crc(body, 0x8408, 0xffff))


def mcb(master, targets):
    """Send POSE every 10 ms, REF_SYS after every tenth, and count the TARGET_STATE received."""
    os.set_blocking(master, False)
    pose = frame(2, struct.pack('<6fB', 0, 0, 0, 0, 0, 0, 0))
    # Red sentry in a match, powered, never hit: the blue robot in the picture is an enemy.
    ref_sys = frame(3, struct.pack('<BHHBfB', 4, 200, 400, 7, 123.0, 0b11))
    start, slot, rest = time.monotonic(), 0, b''
    # Slides 50 ms against the camera over the run, so pictures meet every gap between poses.
    period = 0.01 * (1 + 0.05 / MEASURE_S)
    while True:
        # A frame's last byte lands one wire time (115200 baud 8N1) after its sample.
        due = start + slot * period
        for out in (pose, ref_sys) if slot % 10 == 9 else (pose,):
            due += len(out) * 10 / 115200
            time.sleep(max(0.0, due - time.monotonic()))
            os.write(master, out)
            due += 0.001  # the firmware's next pass
        slot += 1
        try:
            rest += os.read(master, 65536)
        except BlockingIOError:
            continue
        while len(rest) >= 7:
            size = struct.unpack_from('<H', rest, 1)[0] + 9
            if not rest.startswith(b'\xa5') or size > 200:
                rest = rest[1:]
            elif len(rest) < size:
                break
            else:
                targets.value += struct.unpack_from('<H', rest, 5)[0] == 7
                rest = rest[size:]


def lidar_and_extrinsics():
    """Scan a 12 x 8 m room at 10 Hz; publish the camera's extrinsics once, as its driver does."""
    from realsense2_camera_msgs.msg import Extrinsics
    import rclpy
    from rclpy.qos import DurabilityPolicy, QoSProfile
    from sensor_msgs.msg import LaserScan
    rclpy.init()
    node = rclpy.create_node('full_stack_lidar')
    latched = node.create_publisher(
        Extrinsics, '/extrinsics/depth_to_color',
        QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    latched.publish(Extrinsics(rotation=[1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0],
                               translation=[0.015, 0.0, 0.0]))
    scan = LaserScan(angle_min=-math.pi, angle_max=math.pi, angle_increment=2 * math.pi / 719,
                     scan_time=0.1, time_increment=0.1 / 720, range_min=0.15, range_max=12.0)
    scan.header.frame_id = 'lidar'
    for i in range(720):
        a = scan.angle_min + i * scan.angle_increment
        scan.ranges.append(min(6 / max(abs(math.cos(a)), 1e-6), 4 / max(abs(math.sin(a)), 1e-6)))
    scan.intensities = [47.0] * 720
    publisher = node.create_publisher(LaserScan, 'scan_raw', 10)

    def publish():
        scan.header.stamp = node.get_clock().now().to_msg()
        publisher.publish(scan)
    node.create_timer(0.1, publish)
    rclpy.spin(node)


def cpu():
    user, nice, system, idle, wait, *rest = map(
        int, Path('/proc/stat').read_text().splitlines()[0].split()[1:9])
    return idle + wait, user + nice + system + idle + wait + sum(rest)


@pytest.fixture(scope='module')
def result(tmp_path_factory):
    from PIL import Image
    work = tmp_path_factory.mktemp('full_stack')
    (work / 'picture.rgb').write_bytes(Image.open(HERE / 'enemy.jpg').convert('RGB').tobytes())
    master, slave = pty.openpty()
    tty.setraw(slave)
    (work / 'auto.launch.py').write_text(AUTO.format(device=os.ttyname(slave)))
    share = get_package_share_directory('thornbots_pkg')
    env = {**os.environ, 'ROS_LOG_DIR': str(work / 'ros'), 'RMW_IMPLEMENTATION':
           'rmw_fastrtps_cpp', 'FASTRTPS_DEFAULT_PROFILES_FILE':
           f'{share}/config/fastdds_local.xml'}
    env.pop('ROS_AUTOMATIC_DISCOVERY_RANGE', None)
    os.environ.update(env)
    os.environ.pop('ROS_AUTOMATIC_DISCOVERY_RANGE', None)
    targets = multiprocessing.Value('i', 0)
    fakes = [multiprocessing.Process(target=mcb, args=(master, targets), daemon=True),
             multiprocessing.Process(target=lidar_and_extrinsics, daemon=True)]
    jobs = []

    def start(name, *command, env=env):
        with open(work / f'{name}.log', 'w') as log:
            jobs.append(subprocess.Popen(
                command, env=env, stdout=log, stderr=subprocess.STDOUT, start_new_session=True))
        return jobs[-1]

    width, height = NETWORK.split('x')
    try:
        for fake in fakes:
            fake.start()
        auto = start('auto', 'ros2', 'launch', str(work / 'auto.launch.py'))
        camera = start(
            'camera', 'ros2', 'launch', 'realsense_yolov8_nitros_bridge',
            'isaac_ros_yolov8_realsense.launch.py', f'engine_file_path:={ENGINE}',
            'decoder:=yolo26', f'network_image_width:={width}',
            f'network_image_height:={height}', 'enable_serial_bridge:=False',
            env={**env, 'FASTRTPS_DEFAULT_PROFILES_FILE':
                 f'{share}/config/fastdds_local_camera.xml'})
        # The boot service records by default.
        start('video', 'ros2', 'run', 'image_transport', 'republish', '--ros-args',
              '-p', 'in_transport:=raw', '-p', 'out_transport:=compressed',
              '-p', 'out.compressed.jpeg_quality:=80', '-r', 'in:=/color/image_raw',
              '-r', 'out/compressed:=/color/image_raw/compressed')
        start('bag', 'ros2', 'bag', 'record', '-s', 'mcap', '--max-cache-size', '0',
              '-o', str(work / 'bag'), '--topics', '/rosout', '/tf', '/tf_static', '/scan',
              '/odom', '/dji_serial_bridge/pose', '/dji_serial_bridge/ref_sys',
              '/cv/armor_keypoints', '/cv/panel_detections', '/cv/robot_panels',
              '/cv/target_state', '/color/image_raw/compressed', '/color/camera_info')
        report = work / 'report.json'
        load = ['ros2', 'component', 'load', '/yolov8_realsense_container', 'thornbots_pkg',
                'thornbots_pkg::FullStackCamera', '-e', 'use_intra_process_comms:=true',
                '-p', f'picture:={work}/picture.rgb', '-p', f'report:={report}',
                '-p', f'measure_s:={MEASURE_S}']
        for attempt in range(20):
            loaded = subprocess.run(load, env=env, capture_output=True, text=True, timeout=120)
            if 'Unable to find container' not in loaded.stderr:
                break
            time.sleep(1)
        assert loaded.returncode == 0, loaded.stdout + loaded.stderr
        before, deadline = cpu(), time.monotonic() + MEASURE_S + 120
        while not report.exists():
            assert auto.poll() is None and camera.poll() is None, f'a launch exited, see {work}'
            assert time.monotonic() < deadline, f'no report, see {work}'
            time.sleep(1)
        after = cpu()
    finally:
        for job in jobs:
            if job.poll() is None:
                os.killpg(job.pid, signal.SIGINT)
        for job in jobs:
            try:
                job.wait(15)
            except subprocess.TimeoutExpired:
                os.killpg(job.pid, signal.SIGKILL)
                job.wait()
        for fake in fakes:
            fake.kill()
    data = json.loads(report.read_text())
    data.update(network=NETWORK, mcb_target_frames=targets.value,
                cpu_percent=round(100 * (1 - (after[0] - before[0]) / (after[1] - before[1]))))
    print(f"\n{data['pictures']} pictures at {NETWORK}, CPU {data['cpu_percent']}%, "
          f'{targets.value} target frames reached the MCB')
    print('| ms after the picture | arrived | with a target | p50 | p95 | p99 | max |')
    print('|---|---|---|---|---|---|---|')
    for name, s in data['stages'].items():
        print(f"| {name} | {s['arrived']} | {s['useful']} | " + ' | '.join(
            f'{s[key]:.1f}' for key in ('p50', 'p95', 'p99', 'max')) + ' |')
    if REPORT:
        Path(REPORT).write_text(json.dumps(data, indent=1))
    return data


@pytest.mark.parametrize('stage', PER_PICTURE)
def test_no_picture_dropped(result, stage):
    assert result['pictures'] >= 59 * MEASURE_S
    assert result['stages'][stage]['arrived'] == result['pictures']
    assert result['stages'][stage]['useful'] >= 0.99 * result['pictures']


@pytest.mark.parametrize('stage', PER_PICTURE)
def test_within_one_frame(result, stage):
    assert result['stages'][stage]['p99'] < FRAME_MS


def test_target_reaches_the_mcb(result):
    assert result['mcb_target_frames'] > MEASURE_S

# Copyright 2026 Thornbots
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at http://www.apache.org/licenses/LICENSE-2.0
# Unless required by applicable law or agreed to in writing, software distributed under the License
# is distributed on an "AS IS" BASIS, WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND,
# either express or implied. See the License for the specific language governing
# permissions and limitations under the License.
"""Run auto.launch.py under ros2 launch with stand-in executables and kill them."""

import os
from pathlib import Path
import signal
import subprocess
import time

import pytest

PACKAGE = Path(__file__).parents[1]
RESPAWNED = {
    'dji_serial_bridge/dji_serial_bridge_node', 'thornbots_pkg/mcb_relay',
    'thornbots_pkg/target_selector', 'thornbots_pkg/target_tracker',
    'thornbots_pkg/target_manager', 'thornbots_pkg/point_to_cv_target',
    'thornbots_pkg/pose_translator', 'thornbots_pkg/odom_tf_broadcaster',
    'thornbots_pkg/lidar_self_filter', 'thornbots_pkg/lidar_tracker',
    'thornbots_pkg/match_wifi_guard',
    'robot_state_publisher/robot_state_publisher', 'sllidar_ros2/sllidar_node',
    'thornbots_nav/waypoint_nav',
}
LEFT_DEAD = {'thornbots_pkg/mmm'}
NAV2 = {'thornbots_nav/nav2_planner_host'}  # respawned too, with nav_planner:=nav2 only


class Stack:

    def __init__(self, root, *arguments):
        self.starts_dir = root / 'starts'
        self.starts_dir.mkdir()
        self.log = root / 'launch.log'
        self.installs(root)
        environment = {
            **os.environ, 'ROS_LOG_DIR': str(root / 'log'), 'PYTHONDONTWRITEBYTECODE': '1',
            'AMENT_PREFIX_PATH': f"{root}:{os.environ['AMENT_PREFIX_PATH']}",
            'PATH': f"{root / 'bin'}:{os.environ['PATH']}"}
        with self.log.open('w') as output:
            self.process = subprocess.Popen(
                ['ros2', 'launch', str(PACKAGE / 'launch/auto.launch.py'),
                 'match_wifi_off:=true', *arguments],
                stdout=output, stderr=subprocess.STDOUT, env=environment, start_new_session=True)

    def installs(self, root):
        """Install stand-ins that record each start and then wait."""
        (root / 'bin').mkdir()
        (root / 'bin/xacro').write_text('#!/bin/sh\necho "<robot/>"\n')
        (root / 'bin/xacro').chmod(0o755)
        for name in RESPAWNED | LEFT_DEAD | NAV2:
            executable = root / 'lib' / name
            executable.parent.mkdir(parents=True, exist_ok=True)
            starts = self.starts_dir / executable.name
            executable.write_text(f'#!/bin/bash\necho $$ >> {starts}\nexec sleep 300\n')
            executable.chmod(0o755)
        for package in {name.split('/')[0] for name in RESPAWNED | LEFT_DEAD} | {
                'sentry_localization'}:
            marker = root / 'share/ament_index/resource_index/packages' / package
            marker.parent.mkdir(parents=True, exist_ok=True)
            marker.touch()
            (root / 'share' / package / 'launch').mkdir(parents=True)
        (root / 'share/thornbots_nav/config').mkdir()
        for name in ('route.yaml', 'nav2.yaml'):
            (root / 'share/thornbots_nav/config' / name).write_text(
                '/**:\n  ros__parameters:\n    unused: 0\n')
        (root / 'share/sentry_localization/launch/localization.launch.py').write_text(
            'from launch import LaunchDescription\n\n\n'
            'def generate_launch_description():\n    return LaunchDescription([])\n')

    def starts(self, name):
        """Return the PIDs of every start of one executable, oldest first."""
        path = self.starts_dir / name.split('/')[1]
        return [int(pid) for pid in path.read_text().split()] if path.exists() else []

    def wait(self, names, count, timeout=30):
        deadline = time.monotonic() + timeout
        while any(len(self.starts(name)) < count for name in names):
            assert self.process.poll() is None, self.log.read_text()
            assert time.monotonic() < deadline, (
                {name: self.starts(name) for name in names}, self.log.read_text())
            time.sleep(0.1)

    def close(self):
        try:
            os.killpg(self.process.pid, signal.SIGKILL)
        except ProcessLookupError:
            pass
        self.process.wait()


@pytest.fixture
def start(tmp_path):
    stacks = []

    def run(*arguments):
        stacks.append(Stack(tmp_path, *arguments))
        return stacks[-1]

    yield run
    for stack in stacks:
        stack.close()


def test_killed_nodes_restart_without_ending_the_launch(start):
    stack = start('enable_lidar_tracker:=true')
    stack.wait(RESPAWNED | LEFT_DEAD, 1)
    assert not stack.starts(*NAV2)
    for name in RESPAWNED | LEFT_DEAD:
        os.kill(stack.starts(name)[0], signal.SIGKILL)
    stack.wait(RESPAWNED, 2)
    time.sleep(1)
    assert stack.process.poll() is None
    assert {name: len(stack.starts(name)) for name in LEFT_DEAD} == dict.fromkeys(LEFT_DEAD, 1)

    # A stop during the respawn delay ends the launch and starts nothing.
    os.kill(stack.starts('thornbots_pkg/mcb_relay')[1], signal.SIGKILL)
    time.sleep(0.5)
    stack.process.send_signal(signal.SIGINT)
    stack.process.wait(timeout=15)
    assert {len(stack.starts(name)) for name in RESPAWNED} == {2}
    assert 'SIGTERM' not in stack.log.read_text()  # every node ended on the first signal


def test_a_killed_nav2_planner_restarts(start):
    stack = start('nav_planner:=nav2')
    stack.wait(NAV2, 1)
    os.kill(stack.starts(*NAV2)[0], signal.SIGKILL)
    stack.wait(NAV2, 2)
    assert stack.process.poll() is None
    assert len(stack.starts('thornbots_nav/waypoint_nav')) == 1


def test_lidar_looks_start_the_tracker(start):
    start('lidar_looks:=true').wait(['thornbots_pkg/lidar_tracker'], 1)


def test_the_square_route_is_left_dead(start):
    stack = start('nav_route:=square')
    stack.wait(['thornbots_nav/waypoint_nav'], 1)
    os.kill(stack.starts('thornbots_nav/waypoint_nav')[0], signal.SIGKILL)
    time.sleep(3)
    assert stack.process.poll() is None
    assert not stack.starts('thornbots_pkg/lidar_tracker')  # off by default
    assert len(stack.starts('thornbots_nav/waypoint_nav')) == 1


def test_restarts_are_capped_except_for_the_lidar_driver(monkeypatch):
    from launch import LaunchContext
    from launch.launch_description_sources import PythonLaunchDescriptionSource
    import launch_ros.actions

    limits = {}

    class RecordingNode(launch_ros.actions.Node):

        def __init__(self, **kwargs):
            if 'respawn' in kwargs:
                name = f"{kwargs['package']}/{kwargs['executable']}"
                limits[name] = kwargs.get('respawn_max_retries', -1)
            super().__init__(**kwargs)

    monkeypatch.setattr(launch_ros.actions, 'Node', RecordingNode)
    PythonLaunchDescriptionSource(
        str(PACKAGE / 'launch/auto.launch.py')).get_launch_description(LaunchContext())
    assert set(limits) == RESPAWNED | NAV2
    assert limits.pop('sllidar_ros2/sllidar_node') == -1
    assert all(limit > 0 for limit in limits.values()), limits


def test_simulation_leaves_a_crashed_node_dead(start):
    stack = start('real_hardware:=false')
    crashed = 'thornbots_pkg/target_tracker'
    stack.wait([crashed, 'thornbots_pkg/target_manager'], 1)
    os.kill(stack.starts(crashed)[0], signal.SIGKILL)
    time.sleep(3)
    assert stack.process.poll() is None
    assert len(stack.starts(crashed)) == 1

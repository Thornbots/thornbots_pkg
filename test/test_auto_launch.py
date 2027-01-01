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

from launch import LaunchContext
from launch.actions import DeclareLaunchArgument
from launch.launch_description_sources import PythonLaunchDescriptionSource
import pytest

LAUNCH = Path(__file__).parents[1] / 'launch/auto.launch.py'


@pytest.mark.parametrize('arguments', [{}, {'real_hardware': 'false'}])
def test_argument_defaults_resolve_in_declaration_order(arguments):
    description = PythonLaunchDescriptionSource(str(LAUNCH)).get_launch_description(
        LaunchContext())
    context = LaunchContext()
    context.launch_configurations.update(arguments)
    declarations = [e for e in description.entities if isinstance(e, DeclareLaunchArgument)]
    assert declarations
    for declaration in declarations:
        declaration.visit(context)
    expected = 'false' if not arguments else 'true'
    assert context.launch_configurations['mmm_room'] == expected


def _nodes(entities):
    from launch.actions import GroupAction
    from launch_ros.actions import Node
    for entity in entities:
        if isinstance(entity, Node):
            yield entity
        elif isinstance(entity, GroupAction):
            yield from _nodes(entity.get_sub_entities())


def _resolve_real_hardware(value, **arguments):
    from launch.actions import OpaqueFunction

    context = LaunchContext()
    context.launch_configurations.update(real_hardware=value, **arguments)
    description = PythonLaunchDescriptionSource(str(LAUNCH)).get_launch_description(context)
    for entity in description.entities:
        if isinstance(entity, DeclareLaunchArgument):
            entity.visit(context)
        elif isinstance(entity, OpaqueFunction):
            for action in entity.visit(context):
                action.visit(context)
    return context, list(_nodes(description.entities))


@pytest.mark.parametrize('value,hardware', [
    ('true', True), ('True', True), ('TRUE', True), ('1', True),
    ('false', False), ('False', False), ('0', False)])
def test_every_real_hardware_spelling_agrees(value, hardware):
    context, nodes = _resolve_real_hardware(value)
    drivers = [n for n in nodes if n.node_executable in (
        'dji_serial_bridge_node', 'mcb_relay', 'sllidar_node', 'waypoint_nav')]
    assert len(drivers) == 4
    assert [n.condition.evaluate(context) for n in drivers] == [hardware] * 4
    assert context.launch_configurations['mmm_room'] == ('false' if hardware else 'true')
    assert context.launch_configurations['autosave_map'] == ('true' if hardware else 'false')


def test_unknown_real_hardware_spelling_is_rejected():
    from launch.conditions import InvalidConditionExpressionError

    with pytest.raises(InvalidConditionExpressionError):
        _resolve_real_hardware('yes')


@pytest.mark.parametrize('arguments,started', [
    ({}, False),
    ({'nav_planner': 'nav2'}, True),
    ({'nav_planner': 'nav2', 'localization_mode': 'slam', 'load_map': 'true'}, True),
    ({'nav_planner': 'nav2', 'localization_mode': 'slam', 'load_map': 'false'}, False),
    ({'nav_planner': 'nav2', 'nav_route': 'square'}, False),
    ({'nav_planner': 'nav2', 'enable_waypoint_nav': 'false'}, False)])
def test_nav2_runs_only_when_asked_for_and_usable(arguments, started):
    context, nodes = _resolve_real_hardware('true', **arguments)
    host, = [n for n in nodes if n.node_executable == 'nav2_planner_host']
    assert host.condition.evaluate(context) == started
    context, nodes = _resolve_real_hardware('false', **arguments)
    host, = [n for n in nodes if n.node_executable == 'nav2_planner_host']
    assert not host.condition.evaluate(context)


def _parameters(context, node):
    from launch_ros.utilities import evaluate_parameters

    merged = {}
    for entry in evaluate_parameters(context, node._Node__parameters):
        if isinstance(entry, dict):
            merged.update(entry)
    return merged


def test_overridden_target_names_reach_every_consumer():
    context = LaunchContext()
    context.launch_configurations.update(
        {'target_state_topic': '/test/target_state', 'aim_frame': 'test_odom'})
    description = PythonLaunchDescriptionSource(str(LAUNCH)).get_launch_description(context)
    for entity in description.entities:
        if isinstance(entity, DeclareLaunchArgument):
            entity.visit(context)
    nodes = {n.node_executable: n for n in _nodes(description.entities)}
    manager = _parameters(context, nodes['target_manager'])
    relay = _parameters(context, nodes['mcb_relay'])
    idle = _parameters(context, nodes['point_to_cv_target'])
    assert manager['output_topic'] == '/test/target_state'
    assert relay['target_state_input_topic'] == '/test/target_state'
    assert idle['target_state_topic'] == '/test/target_state'
    assert manager['odom_frame'] == idle['odom_frame'] == 'test_odom'
    assert _parameters(context, nodes['target_tracker'])['odom_frame'] == 'test_odom'


REMOVED_ARGUMENTS = {
    'lead_enabled', 'firmware_latency_s', 'chase_settle_s', 'chase_margin_s',
    'v_muzzle', 'fire_lock_s', 'gimbal_lag_s',
}


def test_planner_arguments_moved_to_the_mcb_are_not_declared():
    description = PythonLaunchDescriptionSource(str(LAUNCH)).get_launch_description(
        LaunchContext())
    declared = {e.name for e in description.entities if isinstance(e, DeclareLaunchArgument)}
    assert not declared & REMOVED_ARGUMENTS
    assert {'cv_target_publish_rate_hz', 'idle_direction', 'target_state_topic'} <= declared


@pytest.mark.parametrize('arguments,camera,pose', [
    ({}, 0.0, 0.0), ({'camera_latency_s': '1', 'pose_latency_s': '2'}, 1.0, 2.0)])
def test_latencies_reach_the_tracker_as_floats(arguments, camera, pose):
    from launch_ros.utilities import evaluate_parameters

    context = LaunchContext()
    context.launch_configurations.update(arguments)
    description = PythonLaunchDescriptionSource(str(LAUNCH)).get_launch_description(context)
    for entity in description.entities:
        if isinstance(entity, DeclareLaunchArgument):
            entity.visit(context)
    tracker, = [n for n in _nodes(description.entities) if n.node_executable == 'target_tracker']
    parameters, = evaluate_parameters(context, tracker._Node__parameters)
    # rclcpp aborts target_tracker on an integer override.
    for name, expected in (('camera_latency_s', camera), ('pose_latency_s', pose)):
        assert isinstance(parameters[name], float), name
        assert parameters[name] == expected


@pytest.mark.parametrize('weight,bonus', [('2', '0'), ('1.0', '0.5'), ('-1', '1e-1')])
def test_selector_weights_reach_the_node_as_floats(weight, bonus):
    from launch_ros.utilities import evaluate_parameters

    context = LaunchContext()
    context.launch_configurations.update(
        {'center_weight': weight, 'priority_class_bonus': bonus})
    description = PythonLaunchDescriptionSource(str(LAUNCH)).get_launch_description(context)
    for entity in description.entities:
        if isinstance(entity, DeclareLaunchArgument):
            entity.visit(context)
    selector, = [n for n in _nodes(description.entities) if n.node_executable == 'target_selector']
    parameters, = evaluate_parameters(context, selector._Node__parameters)
    for name, expected in (('center_weight', weight), ('priority_class_bonus', bonus)):
        assert isinstance(parameters[name], float), name
        assert parameters[name] == float(expected)


@pytest.mark.parametrize('arguments,expected', [
    ({}, False), ({'lidar_stamp_from_first_sample': 'true'}, True)])
def test_lidar_stamp_mode_reaches_the_driver_and_defaults_off(arguments, expected):
    context = LaunchContext()
    context.launch_configurations.update(arguments)
    description = PythonLaunchDescriptionSource(str(LAUNCH)).get_launch_description(context)
    for entity in description.entities:
        if isinstance(entity, DeclareLaunchArgument):
            entity.visit(context)
    lidar, = [n for n in _nodes(description.entities) if n.node_executable == 'sllidar_node']
    assert _parameters(context, lidar)['stamp_from_first_sample'] is expected


def test_lidar_driver_respawns_after_a_failed_start(monkeypatch):
    import launch_ros.actions

    nodes = {}

    class RecordingNode(launch_ros.actions.Node):
        def __init__(self, **kwargs):
            nodes[kwargs.get('name', kwargs['executable'])] = kwargs
            super().__init__(**kwargs)

    monkeypatch.setattr(launch_ros.actions, 'Node', RecordingNode)
    PythonLaunchDescriptionSource(str(LAUNCH)).get_launch_description(LaunchContext())
    assert nodes['sllidar_node']['respawn'] is True
    assert nodes['sllidar_node']['respawn_delay'] > 0


def _description_with(environment, arguments=None):
    import os
    from launch.actions import SetEnvironmentVariable, UnsetEnvironmentVariable

    context = LaunchContext()
    context.launch_configurations.update(arguments or {})
    description = PythonLaunchDescriptionSource(str(LAUNCH)).get_launch_description(context)
    saved = dict(os.environ)
    os.environ.clear()
    os.environ.update(environment)
    try:
        for entity in description.entities:
            if isinstance(entity, DeclareLaunchArgument):
                entity.visit(context)
        for entity in description.entities:
            if isinstance(entity, (SetEnvironmentVariable, UnsetEnvironmentVariable)):
                entity.visit(context)
        return dict(context.environment)
    finally:
        os.environ.clear()
        os.environ.update(saved)


def test_remote_dds_is_off_by_default():
    environment = _description_with({'FASTRTPS_DEFAULT_PROFILES_FILE': '/etc/fastdds/profile.xml',
                                     'ROS_LOCALHOST_ONLY': '1'})
    assert 'ROS_LOCALHOST_ONLY' not in environment
    assert 'ROS_AUTOMATIC_DISCOVERY_RANGE' not in environment
    assert environment['FASTRTPS_DEFAULT_PROFILES_FILE'].endswith('config/fastdds_local.xml')


@pytest.mark.parametrize('how', ['argument', 'environment'])
def test_remote_dds_on_restores_the_peer_profile(how):
    environment = {'ROS_AUTOMATIC_DISCOVERY_RANGE': 'LOCALHOST'}
    arguments = {}
    if how == 'argument':
        arguments['remote_dds'] = 'true'
    else:
        environment['THORNBOTS_REMOTE_DDS'] = '1'
    result = _description_with(environment, arguments)
    assert 'ROS_AUTOMATIC_DISCOVERY_RANGE' not in result
    assert result['FASTRTPS_DEFAULT_PROFILES_FILE'] == '/etc/fastdds/profile.xml'


def test_pinned_profiles_have_peers_only_when_remote():
    config = Path(__file__).parents[1] / 'config'
    assert '100.' in (config / 'fastdds_udp_only.xml').read_text()
    import re
    for name in ('fastdds_udp_only_local.xml', 'fastdds_local.xml', 'fastdds_local_camera.xml'):
        local = (config / name).read_text()
        assert set(re.findall(r'<address>([^<]+)</address>', local)) == {'127.0.0.1'}
        # Every id a domain has ports for; id 120's port is the next domain's.
        assert re.findall(r'<maxInitialPeersRange>(\d+)<', local) == ['120']


@pytest.mark.parametrize('remote,profile', [
    ('false', 'fastdds_udp_only_local.xml'), ('true', 'fastdds_udp_only.xml')])
def test_every_node_avoids_shared_memory(monkeypatch, remote, profile):
    import launch_ros.actions
    from launch.utilities import normalize_to_list_of_substitutions, perform_substitutions

    environments = {}

    class RecordingNode(launch_ros.actions.Node):
        def __init__(self, **kwargs):
            environments[kwargs['executable']] = kwargs.get('additional_env', {})
            super().__init__(**kwargs)

    monkeypatch.setattr(launch_ros.actions, 'Node', RecordingNode)
    context = LaunchContext()
    context.launch_configurations['remote_dds'] = remote
    PythonLaunchDescriptionSource(str(LAUNCH)).get_launch_description(context)
    assert {'lidar_self_filter', 'mcb_relay', 'sllidar_node'} <= set(environments)
    config = Path(__file__).parents[1] / 'config'
    assert '<type>SHM' not in (config / profile).read_text()
    for name, environment in environments.items():
        resolved = {key: perform_substitutions(context, normalize_to_list_of_substitutions(value))
                    for key, value in environment.items()}
        assert resolved.get('FASTRTPS_DEFAULT_PROFILES_FILE', '').endswith(f'config/{profile}'), (
            name)
        assert resolved['ROS_AUTOMATIC_DISCOVERY_RANGE'] == 'SYSTEM_DEFAULT', name


@pytest.mark.parametrize('team', ['', 'red', 'blue'])
def test_practice_team_reaches_the_idle_look(team):
    from launch_ros.utilities import evaluate_parameters

    context = LaunchContext()
    context.launch_configurations['seed_explicit_team'] = team
    description = PythonLaunchDescriptionSource(str(LAUNCH)).get_launch_description(context)
    for entity in description.entities:
        if isinstance(entity, DeclareLaunchArgument):
            entity.visit(context)
    look, = [n for n in _nodes(description.entities) if n.node_executable == 'point_to_cv_target']
    parameters, = evaluate_parameters(context, look._Node__parameters)
    assert parameters['explicit_team'] == team


def _executable_parameters(executable, arguments):
    context = LaunchContext()
    context.launch_configurations.update(arguments)
    description = PythonLaunchDescriptionSource(str(LAUNCH)).get_launch_description(context)
    for entity in description.entities:
        if isinstance(entity, DeclareLaunchArgument):
            entity.visit(context)
    node, = [n for n in _nodes(description.entities) if n.node_executable == executable]
    return _parameters(context, node)


@pytest.mark.parametrize('team', ['', 'red', 'blue'])
def test_practice_team_reaches_the_relay(team):
    assert _executable_parameters(
        'mcb_relay', {'seed_explicit_team': team})['explicit_team'] == team


@pytest.mark.parametrize('arguments,recover', [
    ({}, False), ({'recover_after_mcb_reboot': 'true'}, True)])
def test_reboot_recovery_setting_reaches_the_relay(arguments, recover):
    assert _executable_parameters('mcb_relay', arguments)['recover_after_reboot'] is recover


@pytest.mark.parametrize('arguments,use', [({}, True), ({'use_measured_normal': 'false'}, False)])
def test_measured_normals_are_on_unless_turned_off(arguments, use):
    assert _executable_parameters('target_tracker', arguments)['use_measured_normal'] is use


@pytest.mark.parametrize('arguments,std', [({}, 0.0), ({'dead_odom_std': '10'}, 10.0)])
def test_dead_pod_setting_reaches_the_translator_as_a_float(arguments, std):
    value = _executable_parameters('pose_translator', arguments)['dead_odom_std']
    assert isinstance(value, float) and value == std


@pytest.mark.parametrize('value', ['true', 'false'])
def test_lidar_looks_reaches_the_aiming_node(value):
    parameters = _executable_parameters('point_to_cv_target', {'lidar_looks': value})
    assert parameters['lidar_looks'] is (value == 'true')
    assert _executable_parameters('point_to_cv_target', {})['lidar_looks'] is False


def _camera_includes(entities):
    from launch.actions import GroupAction, IncludeLaunchDescription
    for entity in entities:
        if isinstance(entity, GroupAction):
            yield from _camera_includes(entity.get_sub_entities())
        elif (isinstance(entity, IncludeLaunchDescription)
                and 'realsense_yolov8_nitros_bridge' in entity.launch_description_source.location):
            yield entity


@pytest.mark.parametrize('arguments,started', [
    ({}, 0),
    ({'real_hardware': 'false'}, 0),
    ({'detection_producer': 'external'}, 0),
    ({'detection_producer': 'camera'}, 1),
    ({'detection_producer': 'camera', 'real_hardware': '1'}, 1),
])
def test_one_detection_producer_per_mode(arguments, started):
    from launch.actions import OpaqueFunction

    context = LaunchContext()
    context.launch_configurations.update(arguments)
    description = PythonLaunchDescriptionSource(str(LAUNCH)).get_launch_description(context)
    for entity in description.entities:
        if isinstance(entity, (DeclareLaunchArgument, OpaqueFunction)):
            for action in entity.visit(context) or []:
                action.visit(context)
    include, = _camera_includes(description.entities)
    assert int(include.condition.evaluate(context)) == started
    assert not [n for n in _nodes(description.entities)
                if n.node_package in ('sim', 'roi_depth_query', 'realsense_yolov8_nitros_bridge')]


def test_camera_producer_resolves_the_yolo_launch_without_a_second_bridge(tmp_path, monkeypatch):
    package = 'realsense_yolov8_nitros_bridge'
    marker = tmp_path / 'share/ament_index/resource_index/packages' / package
    marker.parent.mkdir(parents=True)
    marker.touch()
    target = tmp_path / 'share' / package / 'launch/isaac_ros_yolov8_realsense.launch.py'
    target.parent.mkdir(parents=True)
    target.write_text('from launch import LaunchDescription\n\n\n'
                      'def generate_launch_description():\n    return LaunchDescription([])\n')
    monkeypatch.setenv('AMENT_PREFIX_PATH', str(tmp_path), prepend=':')
    context = LaunchContext()
    description = PythonLaunchDescriptionSource(str(LAUNCH)).get_launch_description(context)
    include, = _camera_includes(description.entities)
    include.launch_description_source.get_launch_description(context)
    assert include.launch_description_source.location == str(target)
    assert dict(include.launch_arguments) == {'enable_serial_bridge': 'False'}


@pytest.mark.parametrize('arguments,error,message', [
    ({'detection_producer': 'camera', 'real_hardware': 'false'}, RuntimeError,
     'needs real_hardware:=true'),
    ({'detection_producer': 'sim'}, RuntimeError, 'detection_producer'),
])
def test_bad_detection_producer_fails_the_launch(arguments, error, message, capsys):
    from launch.actions import OpaqueFunction

    context = LaunchContext()
    context.launch_configurations.update(arguments)
    description = PythonLaunchDescriptionSource(str(LAUNCH)).get_launch_description(context)
    with pytest.raises(error) as raised:
        for entity in description.entities:
            if isinstance(entity, (DeclareLaunchArgument, OpaqueFunction)):
                for action in entity.visit(context) or []:
                    action.visit(context)
    assert message in str(raised.value) + capsys.readouterr().err

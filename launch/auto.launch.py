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

import os

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, GroupAction, IncludeLaunchDescription, OpaqueFunction,
    SetEnvironmentVariable, SetLaunchConfiguration, UnsetEnvironmentVariable,
)
from launch.conditions import evaluate_condition_expression, IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import (
    Command, EnvironmentVariable, EqualsSubstitution, LaunchConfiguration, PathJoinSubstitution,
    PythonExpression
)
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def _canonical_real_hardware(context):
    on = evaluate_condition_expression(context, [LaunchConfiguration('real_hardware')])
    return [SetLaunchConfiguration('real_hardware', 'true' if on else 'false')]


def _reject_camera_in_sim(context):
    if (LaunchConfiguration('detection_producer').perform(context) == 'camera'
            and LaunchConfiguration('real_hardware').perform(context) == 'false'):
        raise RuntimeError('detection_producer:=camera needs real_hardware:=true; in sim, keep '
                           "detection_producer:=external and use sim's detector")
    return []


def generate_launch_description():
    pkg_share = get_package_share_directory('thornbots_pkg')
    sentry_xacro = os.path.join(pkg_share, 'urdf', 'sentry.urdf.xacro')
    localization_launch = os.path.join(
        get_package_share_directory('sentry_localization'),
        'launch', 'localization.launch.py',
    )

    real_hardware_arg = DeclareLaunchArgument(
        'real_hardware', default_value='true',
        description="Launch dji_serial_bridge_node (the Type-C board's /dji_serial_bridge/pose "
        "source) and sllidar_ros2's driver (/scan) directly. "
        'True by default since running against real hardware is '
        'now the default; set false when running against sim, '
        'which provides /dji_serial_bridge/pose (via pose_emulator) and /scan '
        'itself. Also drives use_sim_time (false when '
        'real_hardware is true -- wall clock -- true otherwise, '
        'since sim publishes /clock): no separate use_sim_time '
        "arg, they're the same knob."
    )
    real_hardware = LaunchConfiguration('real_hardware')
    use_sim_time = PythonExpression(
        ["'false' if '", real_hardware, "' == 'true' else 'true'"]
    )

    lidar_serial_port_arg = DeclareLaunchArgument(
        'lidar_serial_port', default_value='/dev/ttyUSB0',
        description='Serial device for the RPLIDAR A2M8, only used when '
        'real_hardware:=true.'
    )
    lidar_baudrate_arg = DeclareLaunchArgument(
        'lidar_baudrate', default_value='115200',
        description='Baud rate for the RPLIDAR A2M8, only used when '
        'real_hardware:=true.'
    )
    lidar_inverted_arg = DeclareLaunchArgument(
        'lidar_inverted', default_value='false',
        description='Lidar mounted upside down: sllidar negates scan angles so '
        'the scan frame stays z-up. Only used when real_hardware:=true.')
    lidar_stamp_from_first_sample_arg = DeclareLaunchArgument(
        'lidar_stamp_from_first_sample', default_value='false',
        description="sllidar's stamp_from_first_sample: stamp scans with the SDK's estimate of "
        "the sweep's first sample instead of the read's start. Changing it means measuring "
        'scan_pose_time_offset_s again. Only used when real_hardware:=true.')
    lidar_x_arg = DeclareLaunchArgument(
        'lidar_x', default_value='-0.105', description='Lidar X in head frame, meters.')
    lidar_y_arg = DeclareLaunchArgument(
        'lidar_y', default_value='-0.193326', description='Lidar Y in head frame, meters.')
    lidar_z_arg = DeclareLaunchArgument(
        'lidar_z', default_value='0.101293', description='Lidar Z in head frame, meters.')
    lidar_yaw_arg = DeclareLaunchArgument(
        'lidar_yaw', default_value='0.5907', description='Lidar yaw CCW from head +X, radians.')
    lidar_blind_angle_start_arg = DeclareLaunchArgument(
        'lidar_blind_angle_start', default_value='-0.5585',
        description='Self-filter sector start in scan frame, radians CCW from scan zero.')
    lidar_blind_angle_end_arg = DeclareLaunchArgument(
        'lidar_blind_angle_end', default_value='1.0123',
        description='Self-filter sector end in scan frame, radians CCW from scan zero.')

    odom_frame_arg = DeclareLaunchArgument(
        'odom_frame', default_value='nav_odom',
        description='Fused navigation frame; localization corrections stay upstream of raw aim.'
    )
    aim_frame_arg = DeclareLaunchArgument(
        'aim_frame', default_value='odom',
        description='Continuous raw MCB odometry frame used by camera tracking and aim.'
    )

    dds_transport_arg = DeclareLaunchArgument(
        'dds_transport', default_value='default',
        choices=['default', 'udp_only'],
        description='default: mcb_relay, waypoint_nav, nav2_planner_host, '
        'target_selector, sllidar_node and lidar_self_filter use the profile '
        'remote_dds picks (shared memory + UDP); every other node this file '
        'starts itself is always UDP only. udp_only: those six go UDP only '
        "too. Never reaches sentry_localization's nodes or the camera launch."
    )

    remote_dds_arg = DeclareLaunchArgument(
        'remote_dds', default_value=EnvironmentVariable(
            'THORNBOTS_REMOTE_DDS', default_value='false'),
        description='true/false. Off (default): DDS discovery stays on this machine '
        '(config/fastdds_local.xml, no Tailscale initial peers), so '
        '`ros2` on another machine sees nothing. On: the container profile and '
        'the robots Tailscale initial peers, as before. Defaults to '
        '$THORNBOTS_REMOTE_DDS. See README.md, Remote DDS.'
    )

    load_map_arg = DeclareLaunchArgument(
        'load_map', default_value=PythonExpression(
            ["'false' if '", LaunchConfiguration('localization_mode'),
             "' == 'mapping' else 'true'"]),
        description='Forwarded to sentry_localization -- see '
        "sentry_localization's localization.launch.py for what "
        'this controls. Default false under mapping, else true.'
    )
    autosave_map_arg = DeclareLaunchArgument(
        'autosave_map', default_value=LaunchConfiguration('real_hardware'),
        description='Forwarded to sentry_localization: under mapping, save '
        'the map every 30 s to map_save_dir/<boot time>/. '
        'Default real_hardware.'
    )
    map_save_dir_arg = DeclareLaunchArgument(
        'map_save_dir', default_value='/workspaces/isaac_ros-dev/maps',
        description='Forwarded to sentry_localization: directory for map autosaves.'
    )
    map_file_arg = DeclareLaunchArgument(
        'map_file', default_value=os.path.join(
            get_package_share_directory('sentry_localization'),
            'map', 'clean_map'
        ),
        description='Forwarded to sentry_localization -- path (no '
        'extension) to the map to use, in the field frame. Default is '
        'clean_map, an image only: localization_mode:=slam (or mapping '
        'with load_map:=true) needs the map_file of a pose graph a '
        "mapping run saved (see sentry_localization's localization.launch.py)."
    )

    localization_mode_arg = DeclareLaunchArgument(
        'localization_mode', default_value='amcl',
        choices=['slam', 'mapping', 'amcl', 'none'],
        description='Forwarded to sentry_localization -- selects who owns '
        "map->navigation frame. See sentry_localization's "
        'localization.launch.py module docstring for what each '
        'value launches.'
    )
    use_rf2o_arg = DeclareLaunchArgument(
        'use_rf2o', default_value='true',
        description='Forwarded to sentry_localization -- whether rf2o scan '
        'odometry is fused into navigation pose (rf2o_laser_odometry_node on '
        '/scan, fused by ekf_node) instead of passing /odom through raw. True '
        'by default so scan-matched odometry is always in the '
        'fusion; set false for raw /odom passthrough. '
        'Independent of localization_mode. See '
        "sentry_localization's localization.launch.py module "
        'docstring.'
    )

    enable_cv_target_bridge_arg = DeclareLaunchArgument(
        'enable_cv_target_bridge', default_value='true',
        description='Launch point_to_cv_target to publish the odom-frame '
        '/cv/target idle look point while no target is tracked. '
        'Independent of real_hardware -- consumed by mcb_relay '
        "when real_hardware:=true, and by sim's cv_head_aim "
        'node when running against sim.'
    )
    panel_topic_arg = DeclareLaunchArgument(
        'panel_topic', default_value='/cv/panel_detection',
        description='Singular PanelDetection topic (the picked panel), '
        'published by target_selector for debugging and rviz.'
    )
    cv_target_publish_rate_hz_arg = DeclareLaunchArgument(
        'cv_target_publish_rate_hz', default_value='40.0',
        description='point_to_cv_target: idle look publish rate '
        '(also its bench tick), decoupled from the ~60Hz detection rate.'
    )
    idle_direction_arg = DeclareLaunchArgument(
        'idle_direction', default_value='zone', choices=['zone', 'hold'],
        description='With no recent enemy or hit: face the enemy start zone, or hold.'
    )

    red_start_x_arg = DeclareLaunchArgument(
        'red_start_x', default_value='-5.25', description='Red start field X, metres.')
    red_start_y_arg = DeclareLaunchArgument(
        'red_start_y', default_value='-3.0', description='Red start field Y, metres.')
    blue_start_x_arg = DeclareLaunchArgument(
        'blue_start_x', default_value='5.25', description='Blue start field X, metres.')
    blue_start_y_arg = DeclareLaunchArgument(
        'blue_start_y', default_value='-3.0', description='Blue start field Y, metres.')

    enable_waypoint_nav_arg = DeclareLaunchArgument(
        'enable_waypoint_nav', default_value='true',
        description="Launch thornbots_nav's waypoint_nav, which publishes the "
        "MCB's NAV_GOAL route (real_hardware:=true only). The MCB follows it "
        'only with the right switch up.'
    )

    nav_route_arg = DeclareLaunchArgument(
        'nav_route', default_value='pipes', choices=['pipes', 'square'],
        description='waypoint_nav route: pipes (match) or square (off-field '
        '1 m test square from the start, +x then +y).'
    )

    nav_planner_arg = DeclareLaunchArgument(
        'nav_planner', default_value='fixed', choices=['fixed', 'nav2'],
        description='fixed: drive nav_route as written; nav2: Nav2 plans between the ends of '
        'the pipes route, with the fixed route as fallback. Needs absolute localization.'
    )

    enable_target_selector_arg = DeclareLaunchArgument(
        'enable_target_selector', default_value='true',
        description="Launch target_selector to turn roi_depth_query's "
        '/cv/panel_detections (PanelDetectionArray, ALL '
        'detections) into the singular panel_topic. Independent '
        'of real_hardware, same as enable_cv_target_bridge.'
    )
    panel_array_topic_arg = DeclareLaunchArgument(
        'panel_array_topic', default_value='/cv/panel_detections',
        description='PanelDetectionArray topic published by '
        'roi_depth_query/roi_depth_node, consumed by '
        'target_selector.'
    )
    ref_sys_topic_arg = DeclareLaunchArgument(
        'ref_sys_topic', default_value='/dji_serial_bridge/ref_sys',
        description='RefSysStatus topic target_selector reads for the '
        'referee team colour (allied-detection filtering).'
    )
    center_weight_arg = DeclareLaunchArgument(
        'center_weight', default_value='1.0',
        description='target_selector: weight of 3D centrality in the panel '
        'score.'
    )
    priority_class_bonus_arg = DeclareLaunchArgument(
        'priority_class_bonus', default_value='0.5',
        description='target_selector: score bonus for priority_class_ids.'
    )
    priority_class_ids_arg = DeclareLaunchArgument(
        'priority_class_ids', default_value='[2, 6]',
        description='target_selector: class IDs treated as high-value '
        'targets.'
    )

    enable_target_tracker_arg = DeclareLaunchArgument(
        'enable_target_tracker', default_value='true',
        description='Launch target_tracker to publish /cv/target_state '
        '(armor-model EKF in odom) from /cv/robot_panels. '
        'Independent of real_hardware, same as '
        'enable_target_selector.'
    )
    target_state_topic_arg = DeclareLaunchArgument(
        'target_state_topic', default_value='/cv/target_state',
        description='TargetState topic published by target_tracker and read '
        'by mcb_relay, point_to_cv_target and lidar_tracker.'
    )
    pose_latency_s_arg = DeclareLaunchArgument(
        'pose_latency_s', default_value='0.0',
        description='How late POSE stamps are after the MCB reads the head angle, seconds. The '
        "bridge already removes the frame's wire time; anything left is unmeasured")
    camera_latency_s_arg = DeclareLaunchArgument(
        'camera_latency_s', default_value='0.0',
        description='How late the camera stamps a frame after capturing it, seconds')
    use_measured_normal_arg = DeclareLaunchArgument(
        'use_measured_normal', default_value='true', choices=['true', 'false'],
        description="target_tracker: fuse roi_depth_node's plate normals into yaw; see README.md.")
    tf_max_wait_s_arg = DeclareLaunchArgument(
        'tf_max_wait_s', default_value='0.25',
        description='target_tracker: how long a detection waits for the '
        "camera's TF at its capture time before it is dropped. It is "
        'never matched to a newer camera pose. See README.md.'
    )

    # Not ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST: it peers only 4 participant ids, so the
    # nodes of a full stack miss each other.
    remote = ["'", LaunchConfiguration('remote_dds'), "'.lower() in ('1', 'true')"]
    remote_on = IfCondition(PythonExpression(remote))
    remote_off = UnlessCondition(PythonExpression(remote))
    dds_environment = [
        # rcl lets ROS_LOCALHOST_ONLY=1 override the range, which puts SHM back on pinned nodes.
        UnsetEnvironmentVariable('ROS_LOCALHOST_ONLY'),
        UnsetEnvironmentVariable('ROS_AUTOMATIC_DISCOVERY_RANGE', condition=remote_off),
        SetEnvironmentVariable('FASTRTPS_DEFAULT_PROFILES_FILE',
                               os.path.join(pkg_share, 'config', 'fastdds_local.xml'),
                               condition=remote_off),
        UnsetEnvironmentVariable('ROS_AUTOMATIC_DISCOVERY_RANGE', condition=remote_on),
        SetEnvironmentVariable(
            'FASTRTPS_DEFAULT_PROFILES_FILE',
            EnvironmentVariable('FASTRTPS_DEFAULT_PROFILES_FILE',
                                default_value='/etc/fastdds/profile.xml'),
            condition=remote_on),
    ]

    # SYSTEM_DEFAULT on pinned nodes, because LOCALHOST would add SHM back.
    udp_profile = PythonExpression([
        "'", os.path.join(pkg_share, 'config', 'fastdds_udp_only'),
        "' + ('' if ", *remote, " else '_local') + '.xml'"])
    udp_env = {'FASTRTPS_DEFAULT_PROFILES_FILE': udp_profile,
               'ROS_AUTOMATIC_DISCOVERY_RANGE': 'SYSTEM_DEFAULT'}
    # Unpinned nodes get two unused variables instead, so they inherit the environment above.
    pinned = ["'", LaunchConfiguration('dds_transport'), "' == 'udp_only'"]
    shm_env = {
        PythonExpression(["'FASTRTPS_DEFAULT_PROFILES_FILE' if ", *pinned,
                          " else 'THORNBOTS_DDS_UNPINNED_PROFILE'"]): udp_profile,
        PythonExpression(["'ROS_AUTOMATIC_DISCOVERY_RANGE' if ", *pinned,
                          " else 'THORNBOTS_DDS_UNPINNED_RANGE'"]): 'SYSTEM_DEFAULT',
    }

    # Hardware only, so a crash still fails a simulation run. Capped, because each killed node
    # leaves about 0.5 MB in the host's /dev/shm.
    respawn = {'respawn': real_hardware, 'respawn_delay': 2.0, 'respawn_max_retries': 100}

    dji_serial_bridge_node = Node(
        package='dji_serial_bridge',
        executable='dji_serial_bridge_node',
        name='dji_serial_bridge',
        output='screen',
        condition=IfCondition(real_hardware),
        parameters=[{'use_sim_time': use_sim_time}],
        additional_env=udp_env,
        **respawn,
    )

    # Blank mapping has a local-zero map, so it keeps team-start navigation.
    absolute_navigation = ["'", LaunchConfiguration('localization_mode'),
                           "' == 'amcl' or ('", LaunchConfiguration('localization_mode'),
                           "' == 'slam' and '", LaunchConfiguration('load_map'), "' == 'true')"]
    navigation_frame = PythonExpression([
        "'map' if (", *absolute_navigation, ") else '", LaunchConfiguration('odom_frame'), "'"])
    relay_input = PythonExpression([
        "'/localization/map_odom' if (", *absolute_navigation, ") else '/localization/odom'"])
    mcb_relay_node = Node(
        package='thornbots_pkg',
        executable='mcb_relay',
        name='mcb_relay',
        parameters=[{'use_sim_time': use_sim_time,
                     'red_start_x': ParameterValue(
                         LaunchConfiguration('red_start_x'), value_type=float),
                     'red_start_y': ParameterValue(
                         LaunchConfiguration('red_start_y'), value_type=float),
                     'blue_start_x': ParameterValue(
                         LaunchConfiguration('blue_start_x'), value_type=float),
                     'blue_start_y': ParameterValue(
                         LaunchConfiguration('blue_start_y'), value_type=float),
                     'explicit_team': ParameterValue(
                         LaunchConfiguration('seed_explicit_team'), value_type=str),
                     'recover_after_reboot': ParameterValue(
                         LaunchConfiguration('recover_after_mcb_reboot'), value_type=bool),
                     'absolute_pose': ParameterValue(
                         PythonExpression(absolute_navigation), value_type=bool),
                     'target_state_input_topic': LaunchConfiguration('target_state_topic'),
                     'localization_odom_topic': relay_input,
                     'navigation_frame': navigation_frame}],
        output='screen',
        condition=IfCondition(real_hardware),
        additional_env=shm_env,
        **respawn,
    )

    # The square starts at the robot's current pose, so a new process would drive
    # another one: not respawned.
    nav_share = get_package_share_directory('thornbots_nav')
    use_nav2 = ["'", LaunchConfiguration('nav_planner'), "' == 'nav2'"]
    waypoint_nav_node = Node(
        package='thornbots_nav',
        executable='waypoint_nav',
        name='waypoint_nav',
        output='screen',
        condition=IfCondition(PythonExpression([
            "'", real_hardware, "'.lower() == 'true' and '",
            LaunchConfiguration('enable_waypoint_nav'), "'.lower() == 'true'"])),
        parameters=[
            os.path.join(nav_share, 'config', 'route.yaml'),
            # The fixed route repeats route.yaml, which changes nothing.
            PythonExpression(["'", os.path.join(nav_share, 'config', ''), "' + ('nav2.yaml' if ",
                              *use_nav2, " else 'route.yaml')"]),
            {'use_sim_time': use_sim_time,
             'goal_frame': navigation_frame,
             'odom_topic': '/mcb/navigation_odom',
             'route': LaunchConfiguration('nav_route'),
             'planner': LaunchConfiguration('nav_planner'),
             'planning_map_dir': os.path.join(
                 get_package_share_directory('sentry_localization'), 'map')}],
        additional_env=shm_env,
        **{**respawn, 'respawn': PythonExpression([
            "'", real_hardware, "'.lower() == 'true' and '",
            LaunchConfiguration('nav_route'), "' == 'pipes'"])},
    )

    # No name: it would rename every node in the process.
    nav2_planner_node = Node(
        package='thornbots_nav',
        executable='nav2_planner_host',
        output='screen',
        condition=IfCondition(PythonExpression([
            "'", real_hardware, "'.lower() == 'true' and '",
            LaunchConfiguration('enable_waypoint_nav'), "'.lower() == 'true' and '",
            LaunchConfiguration('nav_route'), "' == 'pipes' and ", *use_nav2,
            ' and (', *absolute_navigation, ')'])),
        parameters=[os.path.join(nav_share, 'config', 'nav2.yaml'),
                    {'use_sim_time': use_sim_time}],
        additional_env=shm_env,
        **respawn,
    )

    point_to_cv_target_node = Node(
        package='thornbots_pkg',
        executable='point_to_cv_target',
        name='point_to_cv_target',
        output='screen',
        condition=IfCondition(LaunchConfiguration('enable_cv_target_bridge')),
        parameters=[{
            'use_sim_time': use_sim_time,
            'deterministic_epoch_zero': ParameterValue(
                LaunchConfiguration('deterministic_epoch_zero'), value_type=bool),
            'target_state_topic': LaunchConfiguration('target_state_topic'),
            'output_topic': '/cv/target',
            'odom_frame': LaunchConfiguration('aim_frame'),
            'navigation_frame': LaunchConfiguration('odom_frame'),
            'cv_target_publish_rate_hz': ParameterValue(
                LaunchConfiguration('cv_target_publish_rate_hz'), value_type=float
            ),
            'idle_direction': LaunchConfiguration('idle_direction'),
            'lidar_looks': ParameterValue(
                LaunchConfiguration('lidar_looks'), value_type=bool),
            'red_start_x': ParameterValue(
                LaunchConfiguration('red_start_x'), value_type=float),
            'red_start_y': ParameterValue(
                LaunchConfiguration('red_start_y'), value_type=float),
            'blue_start_x': ParameterValue(
                LaunchConfiguration('blue_start_x'), value_type=float),
            'blue_start_y': ParameterValue(
                LaunchConfiguration('blue_start_y'), value_type=float),
            'ref_sys_topic': LaunchConfiguration('ref_sys_topic'),
            'explicit_team': ParameterValue(
                LaunchConfiguration('seed_explicit_team'), value_type=str),
            'allow_latest_tf': ParameterValue(
                LaunchConfiguration('allow_latest_tf'), value_type=bool),
            'tf_lookup_lag_s': ParameterValue(
                LaunchConfiguration('tf_lookup_lag_s'), value_type=float),
            'nav_tf_lookup_lag_s': ParameterValue(
                LaunchConfiguration('nav_tf_lookup_lag_s'), value_type=float),
        }],
        additional_env=udp_env,
        **respawn,
    )

    target_selector_node = Node(
        package='thornbots_pkg',
        executable='target_selector',
        name='target_selector',
        output='screen',
        condition=IfCondition(LaunchConfiguration('enable_target_selector')),
        parameters=[{
            'use_sim_time':         use_sim_time,
            'panel_array_topic':    LaunchConfiguration('panel_array_topic'),
            'panel_topic':          LaunchConfiguration('panel_topic'),
            'ref_sys_topic':        LaunchConfiguration('ref_sys_topic'),
            'center_weight':        ParameterValue(
                LaunchConfiguration('center_weight'), value_type=float),
            'priority_class_bonus': ParameterValue(
                LaunchConfiguration('priority_class_bonus'), value_type=float),
            'priority_class_ids':   LaunchConfiguration('priority_class_ids'),
        }],
        additional_env=shm_env,
        **respawn,
    )

    target_tracker_node = Node(
        package='thornbots_pkg',
        executable='target_tracker',
        name='target_tracker',
        output='screen',
        condition=IfCondition(LaunchConfiguration('enable_target_tracker')),
        parameters=[{
            'use_sim_time': use_sim_time,
            'pose_latency_s': ParameterValue(
                LaunchConfiguration('pose_latency_s'), value_type=float),
            'camera_latency_s': ParameterValue(
                LaunchConfiguration('camera_latency_s'), value_type=float),
            'robot_panels_topic': '/cv/robot_panels',
            'output_topic': '/cv/tracker/target_state',
            'confidence_decay_tau_s': ParameterValue(
                LaunchConfiguration('confidence_decay_tau_s'), value_type=float),
            'odom_frame': LaunchConfiguration('aim_frame'),
            'tf_max_wait_s': ParameterValue(
                LaunchConfiguration('tf_max_wait_s'), value_type=float
            ),
            'use_measured_normal': ParameterValue(
                LaunchConfiguration('use_measured_normal'), value_type=bool),
        }],
        additional_env=udp_env,
        **respawn,
    )

    target_manager_node = Node(
        package='thornbots_pkg', executable='target_manager', name='target_manager',
        output='screen', additional_env=udp_env,
        condition=IfCondition(LaunchConfiguration('enable_target_manager')),
        parameters=[{
            'use_sim_time': use_sim_time,
            'input_topic': '/cv/tracker/target_state',
            'deterministic_epoch_zero': ParameterValue(
                LaunchConfiguration('deterministic_epoch_zero'), value_type=bool),
            'output_topic': LaunchConfiguration('target_state_topic'),
            'odom_frame': LaunchConfiguration('aim_frame'),
            'confidence_decay_tau_s': ParameterValue(
                LaunchConfiguration('confidence_decay_tau_s'), value_type=float),
        }],
        **respawn,
    )

    lidar_node = Node(
        package='sllidar_ros2',
        executable='sllidar_node',
        name='sllidar_node',
        output='screen',
        condition=IfCondition(real_hardware),
        remappings=[('scan', 'scan_raw')],
        parameters=[{
            'serial_port': LaunchConfiguration('lidar_serial_port'),
            'serial_baudrate': ParameterValue(
                LaunchConfiguration('lidar_baudrate'), value_type=int
            ),
            'frame_id': 'lidar',
            'inverted': ParameterValue(LaunchConfiguration('lidar_inverted'), value_type=bool),
            'stamp_from_first_sample': ParameterValue(
                LaunchConfiguration('lidar_stamp_from_first_sample'), value_type=bool),
            'angle_compensate': True,
            'use_sim_time': use_sim_time,
        }],
        additional_env=shm_env,
        respawn=True,
        respawn_delay=2.0,
    )

    lidar_self_filter_node = Node(
        package='thornbots_pkg',
        executable='lidar_self_filter',
        name='lidar_self_filter',
        output='screen',
        parameters=[{
            'use_sim_time': use_sim_time,
            'blind_angle_start': ParameterValue(
                LaunchConfiguration('lidar_blind_angle_start'), value_type=float),
            'blind_angle_end': ParameterValue(
                LaunchConfiguration('lidar_blind_angle_end'), value_type=float),
        }],
        additional_env=shm_env,
        **respawn,
    )

    lidar_tracker_node = Node(
        package='thornbots_pkg',
        executable='lidar_tracker',
        name='lidar_tracker',
        output='screen',
        condition=IfCondition(PythonExpression([
            "'true' in ('", LaunchConfiguration('enable_lidar_tracker'), "', '",
            LaunchConfiguration('lidar_looks'), "')"])),
        parameters=[{
            'use_sim_time': use_sim_time,
            'saved_map': ParameterValue(PythonExpression(absolute_navigation), value_type=bool),
            'odom_frame': LaunchConfiguration('aim_frame'),
            # Gazebo captures every ray at the scan stamp.
            'scan_is_instantaneous': ParameterValue(use_sim_time, value_type=bool),
            # sllidar reverses the rays of a lidar that is not inverted.
            'rays_reversed': ParameterValue(PythonExpression([
                "'", LaunchConfiguration('lidar_inverted'), "'.lower() != 'true'"]),
                value_type=bool),
            'target_state_topic': LaunchConfiguration('target_state_topic'),
            'panel_array_topic': LaunchConfiguration('panel_array_topic'),
            'ref_sys_topic': LaunchConfiguration('ref_sys_topic'),
            'lidar_obstacle_margin_m': ParameterValue(
                LaunchConfiguration('lidar_obstacle_margin_m'), value_type=float),
        }],
        additional_env=udp_env,
        **respawn,
    )

    pose_translator_node = Node(
        package='thornbots_pkg',
        executable='pose_translator',
        name='pose_translator',
        output='screen',
        parameters=[{
            'use_sim_time': use_sim_time,
            'odom_frame': LaunchConfiguration('aim_frame'),
            'dead_odom_std': ParameterValue(
                LaunchConfiguration('dead_odom_std'), value_type=float),
        }],
        additional_env=udp_env,
        **respawn,
    )

    odom_tf_broadcaster_node = Node(
        package='thornbots_pkg',
        executable='odom_tf_broadcaster',
        name='odom_tf_broadcaster',
        output='screen',
        parameters=[{
            'use_sim_time': use_sim_time,
            'odom_frame': LaunchConfiguration('odom_frame'),
            'aim_frame': LaunchConfiguration('aim_frame'),
        }],
        additional_env=udp_env,
        **respawn,
    )

    robot_description = ParameterValue(
        Command([
            'xacro ', sentry_xacro,
            ' lidar_x:=', LaunchConfiguration('lidar_x'),
            ' lidar_y:=', LaunchConfiguration('lidar_y'),
            ' lidar_z:=', LaunchConfiguration('lidar_z'),
            ' lidar_yaw:=', LaunchConfiguration('lidar_yaw'),
        ]), value_type=str
    )
    robot_state_publisher_node = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[{
            'robot_description': robot_description,
            'use_sim_time': use_sim_time,
            # The 20 Hz default leaves the lidar's TF up to 50 ms behind each scan.
            'publish_frequency': 1000.0,
        }],
        additional_env=udp_env,
        **respawn,
    )

    match_wifi_guard_node = Node(
        package='thornbots_pkg', executable='match_wifi_guard', output='screen',
        condition=IfCondition(LaunchConfiguration('match_wifi_off')),
        parameters=[{'request_file': LaunchConfiguration('match_wifi_request_file')}],
        additional_env=udp_env,
        **respawn,
    )

    # Not respawned: a new process would acknowledge the MCB's save request for a session
    # it no longer has.
    mmm_node = Node(
        package='thornbots_pkg', executable='mmm', output='screen',
        condition=IfCondition(LaunchConfiguration('enable_mmm')),
        parameters=[{
            'use_sim_time': use_sim_time,
            'localization_mode': LaunchConfiguration('localization_mode'),
            'map_save_dir': LaunchConfiguration('map_save_dir'),
            'room': ParameterValue(LaunchConfiguration('mmm_room'), value_type=bool),
            'explicit_team': ParameterValue(
                LaunchConfiguration('seed_explicit_team'), value_type=str),
            'shutdown_after_save': ParameterValue(
                LaunchConfiguration('mmm_shutdown_after_save'), value_type=bool),
            'shutdown_request_file': LaunchConfiguration('mmm_shutdown_request_file'),
            'timeout_s': ParameterValue(LaunchConfiguration('mmm_timeout_s'), value_type=float),
        }], additional_env=udp_env,
    )

    # Resolved only when selected, so sim and CI need no Isaac ROS packages.
    camera_launch_include = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([
            FindPackageShare('realsense_yolov8_nitros_bridge'),
            'launch', 'isaac_ros_yolov8_realsense.launch.py'])),
        launch_arguments={'enable_serial_bridge': 'False'}.items(),
        condition=IfCondition(EqualsSubstitution(
            LaunchConfiguration('detection_producer'), 'camera')),
    )

    localization_launch_include = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(localization_launch),
        launch_arguments={
            'red_start_x': LaunchConfiguration('red_start_x'),
            'red_start_y': LaunchConfiguration('red_start_y'),
            'blue_start_x': LaunchConfiguration('blue_start_x'),
            'blue_start_y': LaunchConfiguration('blue_start_y'),
            'use_sim_time': use_sim_time,
            'odom_frame': LaunchConfiguration('odom_frame'),
            'load_map': LaunchConfiguration('load_map'),
            'map_file': LaunchConfiguration('map_file'),
            'localization_mode': LaunchConfiguration('localization_mode'),
            'use_rf2o': LaunchConfiguration('use_rf2o'),
            'seed_from_raw_odom': LaunchConfiguration('seed_from_raw_odom'),
            'seed_require_team': LaunchConfiguration('seed_require_team'),
            'seed_explicit_team': LaunchConfiguration('seed_explicit_team'),
            'seed_known_team': LaunchConfiguration('seed_known_team'),
            'ekf_frequency_hz': LaunchConfiguration('ekf_frequency_hz'),
            'map_save_dir': LaunchConfiguration('map_save_dir'),
            'initial_x': LaunchConfiguration('initial_x'),
            'initial_y': LaunchConfiguration('initial_y'),
            'amcl_initial_x': LaunchConfiguration('amcl_initial_x'),
            'amcl_initial_y': LaunchConfiguration('amcl_initial_y'),
            'amcl_initial_yaw': LaunchConfiguration('amcl_initial_yaw'),
            'autosave_map': LaunchConfiguration('autosave_map'),
        }.items(),
    )

    return LaunchDescription([
        # First: later defaults read real_hardware.
        real_hardware_arg,
        OpaqueFunction(function=_canonical_real_hardware),
        DeclareLaunchArgument(
            'detection_producer', default_value='external', choices=['external', 'camera'],
            description='Who publishes /cv/panel_detections. external: another launch (the '
            "robot service's YOLO launch, or sim). camera: also start the RealSense/YOLO "
            'launch here (real_hardware:=true only). See README.md, Detection producer.'),
        OpaqueFunction(function=_reject_camera_in_sim),
        DeclareLaunchArgument('deterministic_epoch_zero', default_value='false',
                              description='Initialize the aim timers at simulated clock zero.'),
        DeclareLaunchArgument('match_wifi_off', default_value='false', choices=['true', 'false'],
                              description='Request host Wi-Fi disconnect at confirmed battle.'),
        DeclareLaunchArgument('match_wifi_request_file',
                              default_value='/run/thornbots-net/wifi-off.request',
                              description='Request file exposed by the host Wi-Fi service.'),
        DeclareLaunchArgument('enable_mmm', default_value='true', choices=['true', 'false'],
                              description='Start the in-stack MCB Mapping Machine coordinator.'),
        DeclareLaunchArgument('mmm_room', default_value=use_sim_time, choices=['true', 'false'],
                              description='Room capture without referee/start checks.'),
        DeclareLaunchArgument('mmm_timeout_s', default_value='60.0',
                              description='Wall-clock setup/save timeout in seconds.'),
        DeclareLaunchArgument('mmm_shutdown_after_save', default_value='false',
                              choices=['true', 'false'],
                              description='Request host poweroff after validated Ready save.'),
        DeclareLaunchArgument('mmm_shutdown_request_file',
                              default_value='/run/thornbots-mmm/poweroff.request',
                              description='Request file exposed by the host shutdown service.'),
        DeclareLaunchArgument('operator_inputs_only', default_value='false',
                              choices=['true', 'false'],
                              description='Only UART input and raw pose translation; '
                              'no command producers or relay.'),
        DeclareLaunchArgument('seed_explicit_team', default_value='', choices=['', 'red', 'blue'],
                              description='Practice team without referee, for navigation '
                              'and the idle look; '
                              'never bypasses the AMCL referee gate.'),
        DeclareLaunchArgument('recover_after_mcb_reboot', default_value='false',
                              choices=['true', 'false'],
                              description='mcb_relay resumes corrections near the last accepted '
                              'position when raw odometry restarts mid-match. Off: an MCB '
                              'reboot also loses the heading. See README.md.'),
        DeclareLaunchArgument('dead_odom_std', default_value='0.0',
                              description='/odom 1-sigma (m, m/s) while the MCB reports its pods '
                              'dead (odom_status 2); 0 keeps the normal 1 cm. See README.md.'),
        DeclareLaunchArgument(
            'allow_latest_tf', default_value='true', choices=['true', 'false'],
            description='point_to_cv_target takes the newest TF when true (the robot). '
            'Simulation lockstep sets false: lookups are stamped tf_lookup_lag_s before '
            'now and each miss is counted on ~/latest_tf_fallbacks.'),
        DeclareLaunchArgument('tf_lookup_lag_s', default_value='0.0',
                              description='Age of the odom<-muzzle TF point_to_cv_target reads '
                              'when allow_latest_tf is false: UART delivery of the pose plus '
                              'one pose period.'),
        DeclareLaunchArgument('nav_tf_lookup_lag_s', default_value='0.0',
                              description='Age of the nav_odom->odom TF read when '
                              'allow_latest_tf is false: more than the EKF period (33 ms).'),
        DeclareLaunchArgument(
            'ekf_frequency_hz', default_value='',
            description='Simulation only; forwarded to sentry_localization (empty keeps '
            'config/ekf.yaml).'),
        DeclareLaunchArgument(
            'seed_known_team', default_value='none', choices=['none', 'red', 'blue'],
            description='Simulation only; forwarded to sentry_localization to start the EKF '
            "at once from this team's start."),
        DeclareLaunchArgument(
            'seed_from_raw_odom', default_value='true', choices=['true', 'false'],
            description='Forwarded to sentry_localization: seed EKF x/y from fresh '
            'raw /odom plus team start before starting it; ignores initial_x/y for EKF.'),
        DeclareLaunchArgument(
            'seed_require_team', default_value='true', choices=['true', 'false'],
            description='Forwarded to sentry_localization: require referee team and '
            'subsequent raw /odom near zero before seeding EKF.'),
        DeclareLaunchArgument(
            'initial_x', default_value='0.0',
            description='Deprecated; navigation uses raw odometry plus team start'),
        DeclareLaunchArgument(
            'initial_y', default_value='0.0',
            description='Deprecated; navigation uses raw odometry plus team start'),
        DeclareLaunchArgument(
            'amcl_initial_x', default_value=LaunchConfiguration('initial_x'),
            description='Deprecated; AMCL uses the actual referee team start'),
        DeclareLaunchArgument(
            'amcl_initial_y', default_value=LaunchConfiguration('initial_y'),
            description='Deprecated; AMCL uses the actual referee team start'),
        DeclareLaunchArgument(
            'amcl_initial_yaw', default_value='0.0',
            description='Deprecated; AMCL root starts heading-fixed at yaw zero'),
        lidar_serial_port_arg, lidar_baudrate_arg, lidar_inverted_arg,
        lidar_stamp_from_first_sample_arg,
        lidar_x_arg, lidar_y_arg, lidar_z_arg, lidar_yaw_arg,
        lidar_blind_angle_start_arg, lidar_blind_angle_end_arg,
        odom_frame_arg, aim_frame_arg, dds_transport_arg,
        remote_dds_arg, *dds_environment,
        localization_mode_arg, load_map_arg, autosave_map_arg, map_save_dir_arg, map_file_arg,
        use_rf2o_arg,
        enable_cv_target_bridge_arg, panel_topic_arg,
        cv_target_publish_rate_hz_arg, idle_direction_arg,
        red_start_x_arg, red_start_y_arg, blue_start_x_arg, blue_start_y_arg,
        enable_target_selector_arg, panel_array_topic_arg, ref_sys_topic_arg,
        enable_waypoint_nav_arg, nav_route_arg, nav_planner_arg,
        center_weight_arg, priority_class_bonus_arg, priority_class_ids_arg,
        enable_target_tracker_arg, target_state_topic_arg,
        DeclareLaunchArgument('enable_target_manager', default_value='true'),
        DeclareLaunchArgument('enable_lidar_tracker', default_value='false',
                              choices=['true', 'false'],
                              description='Publish robot tracks seen by the lidar on '
                              '/lidar/tracks and /lidar/markers. Needs a saved map.'),
        DeclareLaunchArgument('lidar_looks', default_value='false',
                              choices=['true', 'false'],
                              description='With no target, turn the head to look at lidar '
                              'tracks the camera has not checked. Starts lidar_tracker.'),
        DeclareLaunchArgument('lidar_obstacle_margin_m', default_value='0.25',
                              description='lidar_tracker: scan points this close to an occupied '
                              'saved-map cell are obstacle, not robot, metres.'),
        DeclareLaunchArgument('confidence_decay_tau_s', default_value='0.60',
                              description='Shared tracker/manager capture-confidence decay.'),
        tf_max_wait_s_arg, use_measured_normal_arg, pose_latency_s_arg, camera_latency_s_arg,
        dji_serial_bridge_node, pose_translator_node, match_wifi_guard_node,
        GroupAction(condition=UnlessCondition(LaunchConfiguration('operator_inputs_only')),
                    actions=[
            mcb_relay_node, waypoint_nav_node, nav2_planner_node, mmm_node,
            target_selector_node, target_tracker_node, target_manager_node,
            point_to_cv_target_node,
            camera_launch_include,
            lidar_node, lidar_self_filter_node, lidar_tracker_node,
            odom_tf_broadcaster_node,
            robot_state_publisher_node,
            localization_launch_include,
        ]),
    ])

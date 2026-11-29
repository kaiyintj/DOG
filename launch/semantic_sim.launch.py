"""Start Go2, FAST-LIO, OVN and optional Nav2 in Gazebo."""

import os
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    EmitEvent,
    IncludeLaunchDescription,
    OpaqueFunction,
    RegisterEventHandler,
    SetEnvironmentVariable,
)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from semantic_mapping.runtime.ovn.verification import (
    DEFAULT_VERIFICATION_PARTITION, PARTITION_VARIANTS, VERIFY_POLICIES,
)


def _compose_simulation(context):
    semantic_share = Path(get_package_share_directory('semantic_mapping'))
    go2_share = Path(get_package_share_directory('go2_config'))
    fast_lio_share = Path(get_package_share_directory('fast_lio'))
    house = go2_share / 'worlds/aws_robomaker/small_house'
    choice = LaunchConfiguration('world').perform(context)
    model_paths = []
    if choice in ('', 'aws_small_house'):
        world = house / 'worlds/small_house.world'
    elif choice == 'aws_hospital':
        hospital = Path(get_package_share_directory('aws_robomaker_hospital_world'))
        world = hospital / 'worlds/hospital.world'
        model_paths.extend([str(hospital / 'models'), str(hospital / 'fuel_models')])
    else:
        world = Path(choice).expanduser()
        for subdir in ('models', 'fuel_models'):
            candidate = world.parent.parent / subdir
            if candidate.is_dir():
                model_paths.append(str(candidate))
    if not world.is_file():
        raise FileNotFoundError(f'Gazebo world not installed: {world}')
    model_paths.extend([str(house / 'models'), context.environment.get('GAZEBO_MODEL_PATH', '')])
    starts = {}
    for axis, default in (('x', '3.5'), ('y', '1.0'),
                          ('z', '0.35'), ('heading', '0.0')):
        starts['world_init_' + axis] = (
            LaunchConfiguration('world_init_' + axis).perform(context) or default)
    # The Go2 child launch has its own ``rviz`` argument, which is kept false
    # to avoid a duplicate URDF RViz window.  Resolve the parent's FAST-LIO
    # choice before including that child so the delayed include below cannot
    # observe the child's same-name override.
    fast_lio_rviz = LaunchConfiguration('rviz').perform(context)
    # The Gazebo Livox plugin publishes a normal PointCloud2 alongside its
    # legacy Livox CustomMsg.  Use the generic FAST-LIO parser by default: the
    # CustomMsg path depends on synthetic per-point timing and can make the
    # simulated odometry diverge after a turn.  Keep both launch arguments so
    # an explicit FAST-LIO comparison (or a hardware-specific config) remains
    # possible without changing this launch file.
    fast_lio_config_path = LaunchConfiguration('fast_lio_config_path').perform(context)
    if not fast_lio_config_path:
        fast_lio_config_path = str(semantic_share / 'config')
    fast_lio_config_file = LaunchConfiguration('fast_lio_config_file').perform(context)
    if not fast_lio_config_file:
        fast_lio_config_file = 'fast_lio_sim_pointcloud2.yaml'

    sensor_gate = Node(
        package='semantic_mapping', executable='sim_sensor_gate',
        name='sim_sensor_gate', output='screen')
    localization = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(fast_lio_share / 'launch/mapping.launch.py')),
        launch_arguments={
            'config_path': fast_lio_config_path,
            'config_file': fast_lio_config_file,
            'use_sim_time': 'true',
            'rviz': fast_lio_rviz,
        }.items())

    def start_localization(event, _context):
        if event.returncode == 0:
            return [localization]
        return [EmitEvent(event=Shutdown(reason='Simulation sensors did not settle for FAST-LIO'))]

    nav_arguments = {'odom_topic': '/Odometry'}
    if nav_params_file := LaunchConfiguration('nav_params_file').perform(context):
        nav_arguments['params_file'] = nav_params_file

    return [
        SetEnvironmentVariable('ROS_LOCALHOST_ONLY', '1'),
        SetEnvironmentVariable('ROS_DOMAIN_ID', LaunchConfiguration('ros_domain_id')),
        SetEnvironmentVariable('GAZEBO_MASTER_URI', LaunchConfiguration('gazebo_master_uri')),
        SetEnvironmentVariable('GAZEBO_MODEL_PATH', os.pathsep.join(filter(None, model_paths))),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(go2_share / 'launch/gazebo.launch.py')),
            launch_arguments={
                'world': str(world), 'use_sim_time': 'true',
                'seed': LaunchConfiguration('seed'),
                'cmd_vel_topic': '/cmd_vel_champ', 'publish_odom_tf': 'false',
                'gui': LaunchConfiguration('gui'), 'rviz': 'false', **starts,
            }.items()),
        RegisterEventHandler(OnProcessExit(
            target_action=sensor_gate, on_exit=start_localization)),
        sensor_gate,
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(semantic_share / 'launch/nav_sim.launch.py')),
            condition=IfCondition(LaunchConfiguration('navigation_enabled')),
            launch_arguments=nav_arguments.items()),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(semantic_share / 'launch/ovn_sim.launch.py')),
            launch_arguments={
                name: LaunchConfiguration(name) for name in (
                    'ovn_config', 'verify_policy', 'verification_partition',
                    'record_dir', 'evidence_mode', 'ovn_explore_enabled',
                )
            }.items(),
        ),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'ontology_profile', default_value='indoor7', choices=['indoor7'],
            description='Go2 indoor profile.'),
        DeclareLaunchArgument('query_backend', default_value='ovn', choices=['ovn']),
        DeclareLaunchArgument('verify_policy', default_value='none', choices=VERIFY_POLICIES),
        DeclareLaunchArgument('verification_partition', default_value=DEFAULT_VERIFICATION_PARTITION,
                              choices=PARTITION_VARIANTS),
        DeclareLaunchArgument(
            'world', default_value='',
            description='aws_small_house, aws_hospital or the path to an existing indoor world.'),
        DeclareLaunchArgument('gui', default_value='true'),
        DeclareLaunchArgument(
            'ovn_config',
            default_value=str(Path(get_package_share_directory('semantic_mapping'))
                              / 'config/ovn_sim.yaml'),
            description='OVN camera and LiDAR calibration and topics.'),
        DeclareLaunchArgument('record_dir', default_value=''),
        DeclareLaunchArgument('evidence_mode', default_value='bounded_views',
                              choices=['bounded_views', 'frames']),
        DeclareLaunchArgument('ovn_explore_enabled', default_value='true',
                              choices=['true', 'false']),
        DeclareLaunchArgument(
            'rviz', default_value='true',
            description='Start FAST-LIO RViz for the live map and odometry.'),
        DeclareLaunchArgument(
            'fast_lio_config_path',
            default_value='',
            description=(
                'Directory containing the FAST-LIO config. Empty uses the '
                'installed semantic_mapping/config Gazebo preset.'),
        ),
        DeclareLaunchArgument(
            'fast_lio_config_file', default_value='',
            description='FAST-LIO config filename within fast_lio_config_path.'),
        DeclareLaunchArgument(
            'seed', default_value='', description='Optional Gazebo random seed for benchmarks.'),
        DeclareLaunchArgument(
            'ros_domain_id', default_value='216',
            description='Isolated local simulation domain; use it for query/monitor terminals.'),
        DeclareLaunchArgument(
            'gazebo_master_uri', default_value='http://127.0.0.1:11357'),
        DeclareLaunchArgument(
            'nav_params_file', default_value='',
            description='Optional Nav2 parameters file; empty keeps nav2_sim_geometry_params.yaml.'),
        DeclareLaunchArgument(
            'navigation_enabled', default_value='true',
            description=(
                'Start Nav2 and the goal bridge. Set false for observation.'),
        ),
        DeclareLaunchArgument('world_init_x', default_value=''),
        DeclareLaunchArgument('world_init_y', default_value=''),
        DeclareLaunchArgument('world_init_z', default_value=''),
        DeclareLaunchArgument('world_init_heading', default_value=''),
        OpaqueFunction(function=_compose_simulation),
    ])

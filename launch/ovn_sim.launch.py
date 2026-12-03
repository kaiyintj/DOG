"""Launch OVN detection, instance mapping and task management."""

import os
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

from semantic_mapping.runtime.ovn.verification import (
    DEFAULT_VERIFICATION_PARTITION, PARTITION_VARIANTS, VERIFY_POLICIES,
)


def generate_launch_description():
    workspace = Path(os.environ.get('OVN_WS', '/home/yk/ws'))
    venv = workspace / '.venv_ovd'
    python = venv / 'bin/python'
    share = Path(get_package_share_directory('semantic_mapping'))
    common = {'use_sim_time': True}
    return LaunchDescription([
        DeclareLaunchArgument('ovn_config', default_value=str(share / 'config/ovn_sim.yaml')),
        DeclareLaunchArgument('verify_policy', default_value='none', choices=VERIFY_POLICIES),
        DeclareLaunchArgument('verification_partition',
                              default_value=DEFAULT_VERIFICATION_PARTITION,
                              choices=PARTITION_VARIANTS),
        DeclareLaunchArgument('record_dir', default_value=''),
        DeclareLaunchArgument('evidence_mode', default_value='bounded_views',
                              choices=['bounded_views', 'frames']),
        DeclareLaunchArgument('ovn_explore_enabled', default_value='true',
                              choices=['true', 'false']),
        Node(package='semantic_mapping', executable='ovn_detector_node',
             output='screen', prefix=str(python),
             parameters=[common, {
                 'ovn_config': LaunchConfiguration('ovn_config'),
                 'weights': str(workspace / '.cache/ultralytics/yolov8l-worldv2.pt'),
                 'record_dir': ParameterValue(LaunchConfiguration('record_dir'), value_type=str),
                 'verify_policy': LaunchConfiguration('verify_policy'),
                 'verification_partition': LaunchConfiguration('verification_partition'),
                 'verification_vocabulary': str(
                     share / 'config/benchmark/small_house_g3_v2_20261114.json'),
                 'query_vocabulary': str(share / 'config/ovn_vocabulary.yaml'),
                 'attribute_config': str(share / 'config/attribute_ovn.yaml'),
             }]),
        Node(package='semantic_mapping', executable='ovn_instance_map_node',
             output='screen',
             parameters=[common, {'evidence_mode': LaunchConfiguration('evidence_mode')}]),
        Node(package='semantic_mapping', executable='ovn_task_manager_node',
             output='screen', parameters=[common, {
                 'explore_enabled': ParameterValue(
                     LaunchConfiguration('ovn_explore_enabled'), value_type=bool),
                 'verify_policy': LaunchConfiguration('verify_policy'),
                 'ovn_config': LaunchConfiguration('ovn_config'),
                 'query_vocabulary': str(share / 'config/ovn_vocabulary.yaml'),
                 'verification_partition': LaunchConfiguration('verification_partition'),
             }]),
    ])

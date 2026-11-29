import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    GroupAction,
    IncludeLaunchDescription,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, SetRemap
from nav2_common.launch import RewrittenYaml


class Nav2RewrittenYaml(RewrittenYaml):
    """Make the BT path available for older profiles that omit the parameter."""

    def substitute_params(self, yaml, param_rewrites):
        # Humble's RewrittenYaml only rewrites keys already present.
        yaml.setdefault('bt_navigator', {}).setdefault('ros__parameters', {}).setdefault(
            'default_nav_to_pose_bt_xml', '')
        super().substitute_params(yaml, param_rewrites)


def generate_launch_description():
    nav2_bringup_dir = get_package_share_directory('nav2_bringup')
    semantic_mapping_dir = get_package_share_directory('semantic_mapping')

    nav2_launch_file = os.path.join(
        nav2_bringup_dir,
        'launch',
        'navigation_launch.py',
    )
    default_params_file = os.path.join(
        semantic_mapping_dir,
        'config',
        'nav2_params.yaml',
    )
    default_bt_file = os.path.join(
        semantic_mapping_dir, 'config', 'nav2_bt_no_blind_spin.xml')
    use_sim_time = LaunchConfiguration('use_sim_time')
    params_file = LaunchConfiguration('params_file')
    bt_xml_file = LaunchConfiguration('bt_xml_file')
    odom_topic = LaunchConfiguration('odom_topic')
    goal_bridge_enabled = LaunchConfiguration('goal_bridge_enabled')
    goal_pose_topic = LaunchConfiguration('goal_pose_topic')
    navigate_to_pose_action = LaunchConfiguration('navigate_to_pose_action')
    configured_params = Nav2RewrittenYaml(
        source_file=params_file,
        param_rewrites={
            'odom_topic': odom_topic,
            'default_nav_to_pose_bt_xml': bt_xml_file,
        },
        convert_types=True,
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='true',
            description='Use the Gazebo simulation clock by default.',
        ),
        DeclareLaunchArgument(
            'params_file',
            default_value=default_params_file,
            description='Full path to the Nav2 parameters file.',
        ),
        DeclareLaunchArgument(
            'bt_xml_file',
            default_value=default_bt_file,
            description='Behavior tree XML for NavigateToPose.',
        ),
        DeclareLaunchArgument(
            'odom_topic',
            default_value='/odom',
            description='Odometry topic consumed by Nav2 nodes.',
        ),
        DeclareLaunchArgument(
            'goal_bridge_enabled',
            default_value='true',
            description=(
                'Forward /goal_pose messages to the Nav2 action server.'),
        ),
        DeclareLaunchArgument(
            'goal_pose_topic',
            default_value='/goal_pose',
            description='PoseStamped semantic goal topic.',
        ),
        DeclareLaunchArgument(
            'navigate_to_pose_action',
            default_value='/navigate_to_pose',
            description='Nav2 NavigateToPose action name.',
        ),
        GroupAction([
            # Humble bt_navigator also translates /goal_pose to its action.
            # Keep the transaction-aware bridge below as the single writer.
            SetRemap(src='/goal_pose', dst='/nav2_internal_goal_pose'),
            # Controller and behaviors (including Spin) share the smoother input.
            # Remap its original output name because ROS applies one remap per name.
            SetRemap(src='cmd_vel', dst='cmd_vel_nav'),
            SetRemap(src='cmd_vel_smoothed', dst='/cmd_vel_champ'),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(nav2_launch_file),
                launch_arguments={
                    'use_sim_time': use_sim_time,
                    'params_file': configured_params,
                }.items(),
            ),
        ]),
        Node(
            package='semantic_mapping',
            executable='nav_goal_bridge_node',
            name='nav_goal_bridge_node',
            output='screen',
            condition=IfCondition(goal_bridge_enabled),
            parameters=[{
                'use_sim_time': use_sim_time,
                'goal_pose_topic': goal_pose_topic,
                'navigate_to_pose_action': navigate_to_pose_action,
            }],
        ),
    ])

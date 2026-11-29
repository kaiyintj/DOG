"""Indoor simulation configuration preserves the platform safety chain."""

import os
from pathlib import Path
import runpy

import pytest
import yaml

PROJECT_ROOT = Path(__file__).resolve().parents[1]


def test_ovn_profile_keeps_simulator_sensor_topics_and_extrinsics():
    with (PROJECT_ROOT / 'config/ovn_sim.yaml').open() as stream:
        preset = yaml.safe_load(stream)

    assert preset['image_topic'] == '/d435i/image_raw'
    assert preset['pointcloud_topic'] == '/livox/lidar'
    assert preset['pointcloud_frame'] == 'mid360_link'
    assert preset['lidar_to_camera_translation'] == [0.0, 0.06, -0.20]
    assert preset['lidar_to_camera_quaternion'] == [0.5, -0.5, 0.5, 0.5]


def test_simulation_goal_checker_terminates_on_standoff_position():
    with (PROJECT_ROOT / 'config/nav2_sim_params.yaml').open() as stream:
        params = yaml.safe_load(stream)
    controller = params['controller_server']['ros__parameters']
    checker = controller['general_goal_checker']
    assert checker['plugin'] == 'nav2_controller::PositionGoalChecker'
    assert checker['xy_goal_tolerance'] == 0.25
    assert 'yaw_goal_tolerance' not in checker


def test_simulation_launch_composes_existing_chain_and_rejects_unknown_profile(
    monkeypatch, tmp_path,
):
    import ament_index_python.packages
    from launch import LaunchContext
    from launch.actions import (
        DeclareLaunchArgument, EmitEvent, IncludeLaunchDescription, OpaqueFunction,
        RegisterEventHandler,
    )
    from launch.events import Shutdown
    from launch.events.process import ProcessExited
    from launch_ros.actions import Node

    monkeypatch.setenv('ROS_LOG_DIR', str(tmp_path / 'logs'))
    # Substitute only the external package index/filesystem, not launch logic.
    monkeypatch.setattr(
        ament_index_python.packages, 'get_package_share_directory',
        lambda name: str(PROJECT_ROOT if name == 'semantic_mapping' else tmp_path / name))
    world = tmp_path / 'go2_config/worlds/aws_robomaker/small_house/worlds/small_house.world'
    world.parent.mkdir(parents=True)
    world.write_text('<sdf version="1.6"><world name="test"/></sdf>')
    entry = runpy.run_path(str(PROJECT_ROOT / 'launch/semantic_sim.launch.py'))
    description = entry['generate_launch_description']()
    context = LaunchContext()
    context.launch_configurations['ontology_profile'] = 'indoor7'
    context.launch_configurations['seed'] = '7'
    context.launch_configurations['verify_policy'] = 'static'
    for action in description.entities:
        if isinstance(action, DeclareLaunchArgument):
            action.execute(context)
    composition = next(
        action for action in description.entities if isinstance(action, OpaqueFunction))
    actions = composition.execute(context)
    nodes = [action for action in actions if isinstance(action, Node)]
    assert [node.node_executable for node in nodes] == ['sim_sensor_gate']
    included = [a for a in actions if isinstance(a, IncludeLaunchDescription)]
    assert len(included) == 3  # FAST-LIO must not start before the sensor gate exits zero.
    arguments = [dict(action.launch_arguments) for action in included]
    assert arguments[0]['cmd_vel_topic'] == '/cmd_vel_champ'
    assert arguments[0]['publish_odom_tf'] == 'false'
    assert arguments[0]['seed'].perform(context) == '7'
    assert arguments[1]['odom_topic'] == '/Odometry'
    assert 'params_file' not in arguments[1]
    assert included[1].condition.evaluate(context) is True
    assert arguments[2]['ovn_config'].perform(context).endswith('config/ovn_sim.yaml')
    assert arguments[2]['verify_policy'].perform(context) == 'static'
    assert context.launch_configurations['ros_domain_id'] != '0'

    context.launch_configurations['nav_params_file'] = '/tmp/custom_nav.yaml'
    overridden = [action for action in composition.execute(context)
                  if isinstance(action, IncludeLaunchDescription)]
    assert dict(overridden[1].launch_arguments)['params_file'] == '/tmp/custom_nav.yaml'

    handler = next(a.event_handler for a in actions if isinstance(a, RegisterEventHandler))
    for returncode in (0, 1):
        event = ProcessExited(
            action=nodes[0], name='sim_sensor_gate', cmd=[], cwd=None, env=None,
            pid=123, returncode=returncode)
        assert handler.matches(event)
        followup = list(handler.handle(event, context))
        if returncode == 0:
            assert len(followup) == 1
            assert isinstance(followup[0], IncludeLaunchDescription)
            fastlio_args = dict(followup[0].launch_arguments)
            assert fastlio_args['config_path'] == str(PROJECT_ROOT / 'config')
            assert fastlio_args['config_file'] == 'fast_lio_sim_pointcloud2.yaml'
            assert dict(followup[0].launch_arguments)['rviz'] == 'true'
        else:
            assert len(followup) == 1
            assert isinstance(followup[0], EmitEvent)
            assert isinstance(followup[0].event, Shutdown)

    context.launch_configurations['ontology_profile'] = 'mistyped_profile'
    profile = next(action for action in description.entities
                   if isinstance(action, DeclareLaunchArgument) and action.name == 'ontology_profile')
    with pytest.raises(RuntimeError, match='ontology_profile'):
        profile.execute(context)

    context.launch_configurations['ontology_profile'] = 'indoor7'
    context.launch_configurations['world'] = str(tmp_path / 'missing.world')
    with pytest.raises(FileNotFoundError, match='Gazebo world not installed'):
        composition.execute(context)


def test_hospital_world_resolves_both_model_directories(monkeypatch, tmp_path):
    import ament_index_python.packages
    from launch import LaunchContext
    from launch.actions import (
        DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction,
        SetEnvironmentVariable,
    )
    from launch.utilities import perform_substitutions

    monkeypatch.setenv('ROS_LOG_DIR', str(tmp_path / 'logs'))
    hospital = tmp_path / 'aws_robomaker_hospital_world'
    world = hospital / 'worlds/hospital.world'
    world.parent.mkdir(parents=True)
    world.write_text('<sdf version="1.6"><world name="test"/></sdf>')
    monkeypatch.setattr(
        ament_index_python.packages, 'get_package_share_directory',
        lambda name: str(PROJECT_ROOT if name == 'semantic_mapping' else tmp_path / name),
    )
    entry = runpy.run_path(str(PROJECT_ROOT / 'launch/semantic_sim.launch.py'))
    description = entry['generate_launch_description']()
    context = LaunchContext()
    context.launch_configurations.update({'world': 'aws_hospital', 'world_init_x': '2.0'})
    for action in description.entities:
        if isinstance(action, DeclareLaunchArgument):
            action.execute(context)
    composition = next(
        action for action in description.entities if isinstance(action, OpaqueFunction))
    actions = composition.execute(context)
    gazebo = next(action for action in actions if isinstance(action, IncludeLaunchDescription))
    arguments = dict(gazebo.launch_arguments)
    assert arguments['world'] == str(world)
    assert arguments['world_init_x'] == '2.0'
    model_path = next(
        action for action in actions
        if isinstance(action, SetEnvironmentVariable)
        and perform_substitutions(context, action.name) == 'GAZEBO_MODEL_PATH'
    )
    assert perform_substitutions(context, model_path.value).split(os.pathsep)[:2] == [
        str(hospital / 'models'), str(hospital / 'fuel_models'),
    ]


def test_simulation_launch_manual_mode_omits_nav2_and_command_writer(monkeypatch, tmp_path):
    import ament_index_python.packages
    from launch import LaunchContext
    from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
    from launch_ros.actions import Node

    root = Path(__file__).resolve().parents[1]
    go2_root = tmp_path / 'go2_config'
    world = go2_root / 'worlds/aws_robomaker/small_house/worlds/small_house.world'
    world.parent.mkdir(parents=True)
    world.write_text('<sdf version="1.6"><world name="test"/></sdf>')
    monkeypatch.setattr(
        ament_index_python.packages, 'get_package_share_directory',
        lambda name: str(root if name == 'semantic_mapping' else go2_root),
    )
    entry = runpy.run_path(str(root / 'launch/semantic_sim.launch.py'))
    description = entry['generate_launch_description']()
    context = LaunchContext()
    context.launch_configurations.update({
        'ontology_profile': 'indoor7', 'navigation_enabled': 'false', 'seed': '7',
    })
    for action in description.entities:
        if isinstance(action, DeclareLaunchArgument):
            action.execute(context)
    composition = next(
        action for action in description.entities if isinstance(action, OpaqueFunction))
    actions = composition.execute(context)
    nodes = [action for action in actions if isinstance(action, Node)]
    assert [node.node_executable for node in nodes] == ['sim_sensor_gate']
    included = [action for action in actions if isinstance(action, IncludeLaunchDescription)]
    assert len(included) == 3
    nav_include = included[1]
    assert nav_include.condition.evaluate(context) is False


def test_delayed_fastlio_rviz_selection_survives_go2_rviz_override(
    monkeypatch, tmp_path,
):
    """A fixed Go2 RViz setting must not shadow FAST-LIO's RViz choice."""
    import ament_index_python.packages
    from launch import LaunchContext
    from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
    from launch.events.process import ProcessExited
    from launch_ros.actions import Node

    root = Path(__file__).resolve().parents[1]
    monkeypatch.setenv('ROS_LOG_DIR', str(tmp_path / 'logs'))
    go2_root = tmp_path / 'go2_config'
    world = go2_root / 'worlds/aws_robomaker/small_house/worlds/small_house.world'
    world.parent.mkdir(parents=True)
    world.write_text('<sdf version="1.6"><world name="test"/></sdf>')
    monkeypatch.setattr(
        ament_index_python.packages, 'get_package_share_directory',
        lambda name: str(root if name == 'semantic_mapping' else go2_root),
    )
    entry = runpy.run_path(str(root / 'launch/semantic_sim.launch.py'))
    description = entry['generate_launch_description']()
    context = LaunchContext()
    context.launch_configurations.update({
        'ontology_profile': 'indoor7', 'navigation_enabled': 'false',
        'rviz': 'true', 'seed': '7',
    })
    for action in description.entities:
        if isinstance(action, DeclareLaunchArgument):
            action.execute(context)
    composition = next(
        action for action in description.entities if isinstance(action, OpaqueFunction))
    actions = composition.execute(context)
    included = [action for action in actions if isinstance(action, IncludeLaunchDescription)]
    assert len(included) == 3
    nodes = [action for action in actions if isinstance(action, Node)]
    gate = next(node for node in nodes if node.node_executable == 'sim_sensor_gate')
    handler = next(action.event_handler for action in actions
                   if hasattr(action, 'event_handler'))

    # IncludeLaunchDescription for Go2 uses its own ``rviz:=false`` argument.
    # It shares the parent context, so emulate that write before the delayed
    # FAST-LIO include is materialised.
    context.launch_configurations['rviz'] = 'false'
    event = ProcessExited(
        action=gate, name='sim_sensor_gate', cmd=[], cwd=None, env=None,
        pid=123, returncode=0,
    )
    followup = list(handler.handle(event, context))
    fastlio_args = dict(followup[0].launch_arguments)
    assert fastlio_args['rviz'] == 'true'


def test_small_house_manifest_targets_are_exact_sdf_model_origins():
    import xml.etree.ElementTree as ET

    with (PROJECT_ROOT / 'config/benchmark/small_house_manifest.yaml').open() as stream:
        manifest = yaml.safe_load(stream)
    worlds = PROJECT_ROOT.parent / 'unitree-go2-ros2/robots/configs/go2_config/worlds'
    world_path = worlds / manifest['world_file']
    if not world_path.is_file():
        pytest.skip('Small House assets are an external go2_config dependency')
    world = ET.parse(world_path).getroot().find('world')
    assert manifest['gt_reference'] == 'sdf_top_level_model_origin'
    assert manifest['gt_frame'] == 'world'
    assert manifest['ontology_profile'] == 'indoor7'
    assert len(manifest['targets']) == 11
    for target in manifest['targets']:
        model = world.find(f"model[@name='{target['gazebo_model']}']")
        assert model is not None
        assert model.findtext('static', 'false').strip() == 'true'
        pose = model.find('pose')
        assert pose.get('frame', '') == ''
        assert [float(value) for value in pose.text.split()] == target['pose']
        assert model.findtext('include/uri') == target['asset']
    by_name = {target['gazebo_model']: target for target in manifest['targets']}
    assert by_name['KitchenTable_01_001']['pose'][:3] == [6.55269, 0.951173, -0.000006]
    assert by_name['ChairA_01_001']['pose'][:3] == [7.11516, 0.209028, 0.024685]


@pytest.mark.parametrize('seed', ['', '7'])
def test_seed_reaches_the_actual_champ_gazebo_command(seed, monkeypatch, tmp_path):
    from launch import LaunchContext
    from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction
    from launch.utilities import perform_substitutions

    monkeypatch.setenv('ROS_LOG_DIR', str(tmp_path / 'logs'))
    source = PROJECT_ROOT.parent / 'unitree-go2-ros2/champ/champ_gazebo/launch/gazebo.launch.py'
    if not source.is_file():
        pytest.skip('CHAMP Gazebo is an external simulation dependency')
    description = runpy.run_path(str(source))['generate_launch_description']()
    context = LaunchContext()
    context.launch_configurations['seed'] = seed
    actions = list(description.entities)
    for action in list(actions):
        if isinstance(action, DeclareLaunchArgument):
            action.execute(context)
        elif isinstance(action, OpaqueFunction):
            actions.extend(action.execute(context))
    commands = [[perform_substitutions(context, part) for part in action.cmd]
                for action in actions if isinstance(action, ExecuteProcess)]
    gazebo = next(command for command in commands if command[0] == 'gzserver')
    assert [part for part in gazebo if part.startswith('--seed')] == (
        [f'--seed={seed}'] if seed else [])

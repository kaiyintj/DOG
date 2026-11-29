import ast
import importlib.util
from pathlib import Path
import runpy
import xml.etree.ElementTree as ET

from launch import LaunchContext
import yaml

PROJECT_ROOT = Path(__file__).resolve().parents[1]


def load_yaml(relative_path):
    with (PROJECT_ROOT / relative_path).open(encoding='utf-8') as stream:
        return yaml.safe_load(stream)


def test_nav2_uses_conservative_go2_footprint_and_inflation():
    params = load_yaml('config/nav2_params.yaml')
    local = params['local_costmap']['local_costmap']['ros__parameters']
    global_map = params['global_costmap']['global_costmap']['ros__parameters']

    local_footprint = ast.literal_eval(local['footprint'])
    global_footprint = ast.literal_eval(global_map['footprint'])

    assert local_footprint == global_footprint
    assert max(abs(point[0]) for point in local_footprint) >= 0.35
    assert max(abs(point[1]) for point in local_footprint) >= 0.22
    assert local['footprint_padding'] >= 0.05
    assert local['inflation_layer']['inflation_radius'] >= 0.85
    assert global_map['inflation_layer']['inflation_radius'] >= 0.85


def test_nav2_progress_checker_matches_deliberate_slowdown():
    params = load_yaml('config/nav2_params.yaml')
    controller = params['controller_server']['ros__parameters']
    progress = controller['progress_checker']

    assert progress['required_movement_radius'] <= 0.15
    assert progress['movement_time_allowance'] >= 20.0
    assert controller['FollowPath']['BaseObstacle.scale'] >= 0.2


def test_simulation_goal_checker_ignores_drifting_yaw():
    params = load_yaml('config/nav2_sim_params.yaml')
    checker = params['controller_server']['ros__parameters']['general_goal_checker']
    assert checker['plugin'] == 'nav2_controller::PositionGoalChecker'
    assert checker['xy_goal_tolerance'] <= 0.30
    assert 'yaw_goal_tolerance' not in checker


def test_nav2_declares_rewriteable_odom_topic():
    params = load_yaml('config/nav2_params.yaml')

    assert params['bt_navigator']['ros__parameters']['odom_topic'] == '/odom'
    assert (
        params['controller_server']['ros__parameters']['odom_topic']
        == '/odom'
    )
    assert (
        params['velocity_smoother']['ros__parameters']['odom_topic']
        == 'odom'
    )

    launch_source = (
        PROJECT_ROOT / 'launch' / 'nav_with_remap.launch.py'
    ).read_text(encoding='utf-8')
    assert "'odom_topic'" in launch_source
    assert "'odom_topic': odom_topic" in launch_source


def test_navigate_recovery_tree_drops_spin_and_bounds_retries():
    tree = ET.parse(PROJECT_ROOT / 'config/nav2_bt_no_blind_spin.xml')
    recovery = tree.find(".//RecoveryNode[@name='NavigateRecovery']")
    assert recovery is not None
    assert recovery.attrib['number_of_retries'] == '3'
    actions = recovery.find(".//RoundRobin[@name='RecoveryActions']")
    assert [node.tag for node in actions] == ['Sequence', 'Wait', 'BackUp']
    assert actions[0].attrib['name'] == 'ClearingActions'
    assert len(actions[0].findall('ClearEntireCostmap')) == 2
    assert tree.find('.//Spin') is None


def test_bt_path_rewrites_old_profile_without_existing_key(tmp_path):
    path = PROJECT_ROOT / 'launch/nav_with_remap.launch.py'
    spec = importlib.util.spec_from_file_location('nav_with_remap', path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    source = PROJECT_ROOT / 'config/nav2_sim_geometry_params.yaml'
    bt = str(PROJECT_ROOT / 'config/nav2_bt_no_blind_spin.xml')
    params = module.Nav2RewrittenYaml(
        source_file=str(source),
        param_rewrites={'odom_topic': '/navigation/odometry',
                        'default_nav_to_pose_bt_xml': bt}, convert_types=True)
    rewritten = Path(params.perform(LaunchContext()))
    try:
        data = yaml.safe_load(rewritten.read_text())
        assert data['bt_navigator']['ros__parameters']['default_nav_to_pose_bt_xml'] == bt
        assert data['bt_navigator']['ros__parameters']['odom_topic'] == '/navigation/odometry'
    finally:
        rewritten.unlink()
    launch_source = path.read_text()
    assert "'bt_xml_file'" in launch_source
    assert "'nav2_bt_no_blind_spin.xml'" in launch_source
    assert "'default_nav_to_pose_bt_xml': bt_xml_file" in launch_source


def test_setup_installs_behavior_tree_xml(monkeypatch):
    captured = {}
    monkeypatch.chdir(PROJECT_ROOT)
    monkeypatch.setattr('setuptools.setup', lambda **kwargs: captured.update(kwargs))
    runpy.run_path(str(PROJECT_ROOT / 'setup.py'))
    data_files = dict(captured['data_files'])
    assert 'config/nav2_bt_no_blind_spin.xml' in data_files['share/semantic_mapping/config']


def test_nav_launch_routes_controller_and_behaviors_through_the_smoother():
    launch_source = (PROJECT_ROOT / 'launch/nav_with_remap.launch.py').read_text()

    assert "SetRemap(src='cmd_vel', dst='cmd_vel_nav')" in launch_source
    assert "SetRemap(src='cmd_vel_smoothed', dst='/cmd_vel_champ')" in launch_source


def test_nav_launch_keeps_custom_bridge_as_only_goal_action_writer():
    launch_source = (
        PROJECT_ROOT / 'launch' / 'nav_with_remap.launch.py'
    ).read_text(encoding='utf-8')

    assert 'GroupAction([' in launch_source
    assert "SetRemap(src='/goal_pose', dst='/nav2_internal_goal_pose')" in launch_source
    assert "executable='nav_goal_bridge_node'" in launch_source


def test_simulation_nav_profile_uses_lidar_for_local_and_global_costmaps():
    params = load_yaml('config/nav2_sim_geometry_params.yaml')
    controller = params['controller_server']['ros__parameters']
    local = params['local_costmap']['local_costmap']['ros__parameters']
    global_map = params['global_costmap']['global_costmap']['ros__parameters']
    sim_source = (
        PROJECT_ROOT / 'launch' / 'nav_sim.launch.py'
    ).read_text(encoding='utf-8')

    assert "'nav2_sim_geometry_params.yaml'" in sim_source
    assert controller['FollowPath']['use_collision_detection'] is True
    assert local['plugins'] == ['voxel_layer', 'inflation_layer']
    assert global_map['plugins'] == ['obstacle_layer', 'inflation_layer']
    assert global_map['obstacle_layer']['pointcloud']['topic'] == '/cloud_registered_body'

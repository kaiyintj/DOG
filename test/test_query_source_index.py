import numpy as np

from semantic_mapping.runtime.query_source_index import QuerySourceIndex


def test_only_candidate_keys_with_positive_query_support_return_views():
    index = QuerySourceIndex(2)
    pose = np.eye(4)
    updates = {(0, 0, 0): (1., np.array([.1, .9])),
               (1, 0, 0): (1., np.array([.9, .1])),
               (2, 0, 0): (0., np.array([0., 1.]))}
    index.record(('camera', 10), pose, pose, updates, 12)
    updates[(0, 0, 0)][1][:] = [1., 0.]  # stored snapshot must not change
    assert not index.supporting_views([(1, 0, 0), (2, 0, 0)], 1)
    view = index.supporting_views([(0, 0, 0)], 1)[0]
    assert view['image_ns'] == 10 and view['observation_ns'] == 12
    assert view['supported_keys'] == [(0, 0, 0)]
    assert view['traversability'] == 'UNVERIFIED'
    assert not index.supporting_views([(0, 0, 0)], 1, live_keys=[])


def test_duplicate_sources_do_not_refresh_and_index_is_bounded_and_resettable():
    index = QuerySourceIndex(2)
    pose = np.eye(4)
    update = {(0, 0, 0): (1., np.array([1.]))}
    for stamp in (10, 20):
        assert index.record(('camera', stamp), pose, pose, update, stamp)
    assert not index.record(('camera', 10), pose, pose, update, 30)
    assert index.record(('camera', 30), pose, pose, update, 30)
    assert [v['image_ns'] for v in index.supporting_views([(0, 0, 0)], 0)] == [20, 30]
    index.clear()
    assert not index.supporting_views([(0, 0, 0)], 0)


def test_geometry_profile_uses_lidar_without_semantic_map_or_unknown_shortcuts():
    from pathlib import Path
    import yaml
    root = Path(__file__).resolve().parents[1]
    original = yaml.safe_load((root / 'config/nav2_sim_params.yaml').read_text())
    params = yaml.safe_load((root / 'config/nav2_sim_geometry_params.yaml').read_text())
    geometry = params['global_costmap']['global_costmap']['ros__parameters']
    assert geometry['plugins'] == ['obstacle_layer', 'inflation_layer']
    assert geometry['obstacle_layer']['pointcloud']['topic'] == '/cloud_registered_body'
    assert params['planner_server']['ros__parameters']['GridBased']['allow_unknown'] is False
    assert params['controller_server']['ros__parameters']['FollowPath']['use_collision_detection'] is True
    assert geometry['footprint'] == original['global_costmap']['global_costmap']['ros__parameters']['footprint']

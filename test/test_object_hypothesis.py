import numpy as np

from semantic_mapping.runtime.object_hypothesis import HypothesisOptions, rank_object_hypotheses
from semantic_mapping.offline.retrieval_clusters import QueryClusterPolicy, rank_query_clusters

POLICY = QueryClusterPolicy(
    query_max_candidates=5000, query_cluster_radius_m=0.45, query_cluster_min_voxels=3,
    query_cluster_min_evidence=3.0, query_class_max_extent_m=(100.0,) * 3 + (2.0, 4.0, 10.0, 4.0),
    query_cluster_support_weight=0.08, query_distance_weight=0.01)


def voxels(rng, centres, per=20):
    items = []
    for c in centres:
        for _ in range(per):
            key = tuple(int(v) for v in np.floor((np.asarray(c) + rng.normal(0, .12, 3)) / .1))
            items.append({'key': key, 'pos': (np.asarray(key) + .5) * .1,
                          'score': float(rng.uniform(.3, 1)), 'similarity': 0.0,
                          'class_probability': .5, 'evidence': float(rng.uniform(1, 8))})
    return list({v['key']: v for v in items}.values())


def test_defaults_match_production_ranking():
    rng = np.random.default_rng(0)
    items = voxels(rng, [(0, 0, .5), (3, 0, .5), (3.3, 0, .5), (8, 8, .4)])
    old, _ = rank_query_clusters(items, POLICY, robot_position=np.zeros(3), query_class_idx=3)
    new, _ = rank_object_hypotheses(items, POLICY, robot_position=np.zeros(3), query_class_idx=3)
    assert [set(c['voxel_keys']) for c in old] == [set(c['voxel_keys']) for c in new]
    for a, b in zip(old, new):
        np.testing.assert_allclose(a['pos'], b['pos'], atol=1e-6)
        assert abs(a['utility'] - b['utility']) < 1e-9


def test_member_point_is_an_admitted_voxel_and_3d_separates_layers():
    rng = np.random.default_rng(1)
    items = voxels(rng, [(0, 0, .4), (0, 0, 1.4)])
    opts = HypothesisOptions(connectivity='3d', representative='member')
    ranked, _ = rank_object_hypotheses(items, POLICY, query_class_idx=3, options=opts)
    assert len(ranked) == 2
    for c in ranked:
        assert any(np.allclose(c['pos'], (np.asarray(k) + .5) * .1) for k in c['voxel_keys'])


def test_split_keeps_oversize_cluster_and_relative_support_prefers_mass():
    rng = np.random.default_rng(2)
    row = [(x, 0, .5) for x in np.arange(0, 3.0, .1)]
    items = voxels(rng, row, per=3)
    assert rank_object_hypotheses(items, POLICY, query_class_idx=3)[0] == []
    split, diag = rank_object_hypotheses(
        items, POLICY, query_class_idx=3, options=HypothesisOptions(split_oversize=True))
    assert split and diag['oversize_split'] == 1
    assert all(np.ptp([k[0] for k in c['voxel_keys']]) * .1 <= 2.0 for c in split)

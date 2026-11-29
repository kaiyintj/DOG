import json
from types import SimpleNamespace

import numpy as np
import pytest

from semantic_mapping.offline.evaluate_object_retrieval import (
    build_trees, evidence_probabilities, load_inputs, retrieval_class, score_candidate,
)
from semantic_mapping.offline.select_blind_scenes import eligible, stratified_order


def _instance(instance_id, label, query, role, points):
    points = np.asarray(points, dtype=np.float64)
    return {
        'instance_id': instance_id, 'label': label, 'query': query, 'role': role,
        'points': points, 'structural': False,
        'keys': {tuple(k) for k in np.floor(points / 0.1).astype(int).tolist()},
    }


def _box(x0, y0, z0, z1):
    grid = np.arange(0.0, 0.4, 0.02)
    xs, ys = np.meshgrid(x0 + grid, y0 + grid)
    layers = [np.column_stack([xs.ravel(), ys.ravel(), np.full(xs.size, z)])
              for z in np.arange(z0, z1 + 1e-9, 0.02)]
    return np.vstack(layers)


def test_retrieval_class_uses_whole_tokens():
    assert retrieval_class('Office Chair') == ('chair', 'positive')
    assert retrieval_class('desk') == ('table', 'positive')
    assert retrieval_class('tablet') == (None, None)
    assert retrieval_class('bedside table') == ('table', 'ambiguous')
    assert retrieval_class('bookshelves') == ('shelf', 'ambiguous')


def test_evidence_probabilities_remove_symmetric_prior():
    alpha = np.array([[1.0, 1.0, 3.0], [1.0, 1.0, 1.0]])
    probability = evidence_probabilities(alpha, 1.0)
    np.testing.assert_allclose(probability[0], [0.0, 0.0, 1.0])
    np.testing.assert_allclose(probability[1], [1 / 3] * 3)


def test_score_candidate_separates_hit_mix_and_floating_centroid():
    first = _instance(1, 'chair', 'chair', 'positive', _box(0.0, 0.0, 0.0, 0.8))
    second = _instance(2, 'chair', 'chair', 'positive', _box(1.0, 0.0, 0.0, 0.8))
    instances = [first, second]
    trees = build_trees(instances)
    single = {'pos': [0.2, 0.2, 0.4], 'voxel_keys': sorted(first['keys'])}
    mixed = {'pos': [0.2, 0.2, 0.4],
             'voxel_keys': sorted(first['keys'] | second['keys'])}
    gap = {'pos': [0.7, 0.2, 0.4], 'voxel_keys': sorted(first['keys'] | second['keys'])}

    hit = score_candidate(single, trees, instances, 'chair')
    assert hit['status'] == 'HIT' and hit['instance_correct']
    assert hit['footprint_instance_correct']

    mix = score_candidate(mixed, trees, instances, 'chair')
    assert mix['status'] == 'HIT' and mix['target_instances_mixed'] == 2
    assert not mix['instance_correct']

    miss = score_candidate(gap, trees, instances, 'chair')
    assert miss['status'] == 'WRONG_TARGET' and not miss['footprint_hit']


def test_score_candidate_marks_ambiguous_gt_unresolved():
    stool = _instance(5, 'bedside table', 'table', 'ambiguous', _box(0.0, 0.0, 0.0, 0.5))
    trees = build_trees([stool])
    result = score_candidate(
        {'pos': [0.2, 0.2, 0.5], 'voxel_keys': []}, trees, [stool], 'table')
    assert result['status'] == 'GT_UNRESOLVED'


@pytest.mark.parametrize('role', ['positive', 'ambiguous'])
def test_surface_hit_cannot_combine_distances_from_different_instances(role):
    instances = [
        _instance(1, 'chair', 'chair', role, [[.08, 0., 0.]]),
        _instance(2, 'chair', 'chair', role, [[0., 0., 2.]]),
    ]
    result = score_candidate({'pos': [0., 0., 0.], 'voxel_keys': []},
                             build_trees(instances), instances, 'chair')
    assert result['status'] == 'WRONG_TARGET'
    assert not result['instance_correct']


def test_surface_hit_uses_nearest_instance_meeting_both_constraints():
    instances = [
        _instance(1, 'chair', 'chair', 'positive', [[.08, 0., 0.]]),
        _instance(2, 'chair', 'chair', 'positive', [[0., 0., .085]]),
    ]
    result = score_candidate({'pos': [0., 0., 0.], 'voxel_keys': []},
                             build_trees(instances), instances, 'chair')
    assert result['status'] == 'HIT' and result['nearest_instance'] == 2
    assert result['surface_xy_m'] == 0.
    assert result['surface_3d_m'] == pytest.approx(.085)


def test_cache_adapter_rejects_mismatched_source_event_voxel_keys(tmp_path):
    keys = np.array([[0, 0, 0], [1, 0, 0]])
    probabilities = np.full((2, 8), 1 / 8)
    np.savez(tmp_path / 'arms.npz', voxel_keys=keys, B0=probabilities, B1=probabilities)
    np.savez(tmp_path / 'alpha.npz', voxel_keys=keys, alpha=np.ones((2, 8)))
    source = tmp_path / 'source'
    (source / 'config').mkdir(parents=True)
    (source / 'config/protocol.json').write_text(json.dumps(
        {'scene_id': 'fixture', 'parameters': {'evidence_prior': 1.}}))
    args = SimpleNamespace(four_arm=tmp_path / 'arms.npz', alpha=tmp_path / 'alpha.npz',
                           events=tmp_path / 'events.npz', source_run=source,
                           scene='fixture', query_parameters=None)
    np.savez(args.events, ids=[0, 1], budget=[1., 2.], keys=keys[::-1])
    with pytest.raises(ValueError, match='Source-event voxel keys'):
        load_inputs(args)
    np.savez(args.events, ids=[0, 1], budget=[1., 2.], keys=keys)
    np.testing.assert_array_equal(load_inputs(args)[2], [1., 2.])


def test_blind_selection_excludes_used_and_is_seeded():
    types = {f's{i:02d}': ('office' if i % 2 else 'kitchen') for i in range(20)}
    types.update({'06b5863f73': 'bedroom / hotel', 'bath': 'bathroom'})
    pool = eligible(list(types), types)
    assert '06b5863f73' not in pool and 'bath' not in pool
    first = stratified_order(pool, types, 6, np.random.default_rng(3))
    second = stratified_order(pool, types, 6, np.random.default_rng(3))
    assert first == second
    selected, reserves = first
    assert len(selected) == 6 and not set(selected) & set(reserves)
    assert sum(types[s] == 'office' for s in selected) == 3

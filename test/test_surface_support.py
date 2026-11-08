"""Necessary checks: geometric grouping, identity case, and unchanged budgets."""
import numpy as np

from semantic_mapping.offline.surface_support import normalize_surface_support
from semantic_mapping.runtime.voxel_map import VoxelMap


def planes():
    x, y = np.meshgrid(np.linspace(.01, .02, 3), np.linspace(.01, .02, 3))
    a = np.column_stack((x.ravel(), y.ravel(), np.full(9, .01)))
    x, y = np.meshgrid(np.linspace(.04, .06, 5), np.linspace(.04, .06, 5))
    b = np.column_stack((x.ravel(), y.ravel(), np.full(25, .055)))
    points = np.concatenate((a, b)).astype(np.float32)
    p = np.full((34, 8), .02)
    p[:9, 3] = .86
    p[9:, 1] = .86
    return points, np.log(p).astype(np.float32)


def test_observed_parallel_surfaces_separate_and_cap_changes_only_proportions():
    points, logits = planes()
    result = normalize_surface_support(points, points, logits, np.ones(34))
    assert len(set(result['components'])) == 2
    assert result['stats']['support_reweighted_events'] == 1
    np.testing.assert_allclose(result['normalized_probability'][0, [1, 3]], [.44, .44], atol=1e-7)
    assert result['original_probability'][0, 1] > result['original_probability'][0, 3]


def test_one_surface_is_exact_identity_even_with_unequal_quality():
    points, logits = planes()
    points, logits = points[:9], logits[:9]
    result = normalize_surface_support(points, points, logits, np.linspace(.2, 1., 9))
    assert len(set(result['components'])) == 1
    np.testing.assert_array_equal(result['logits'], logits)


def test_parent_budget_and_source_dedup_remain_identical():
    points, logits = planes()
    q = np.linspace(.2, 1., 34).astype(np.float32)
    result = normalize_surface_support(points, points, logits, q)
    maps = [VoxelMap(K=8, voxel_size=.1, evidence_decay=1., max_frame_evidence=3.) for _ in range(2)]
    for vm, p in zip(maps, [logits, result['logits']]):
        vm.update(points, q, p, timestamp_sec=1., source_id=('camera', 1000000000))
    key = (0, 0, 0)
    assert maps[0].last_effective_updates[key][0] == maps[1].last_effective_updates[key][0]
    np.testing.assert_allclose(maps[1].last_effective_updates[key][1], result['normalized_probability'][0], atol=1e-7)
    np.testing.assert_allclose(maps[0].voxels[key]['alpha'].sum(), maps[1].voxels[key]['alpha'].sum(), atol=1e-6)
    previous = maps[1].voxels[key]['alpha'].copy()
    maps[1].update(points, q, result['logits'], timestamp_sec=1.1, source_id=('camera', 1000000000))
    np.testing.assert_array_equal(maps[1].voxels[key]['alpha'], previous)

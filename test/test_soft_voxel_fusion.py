"""Three numerical properties needed by the one spatial-association trial."""

import numpy as np

from semantic_mapping.runtime.soft_voxel_fusion import soft_voxel_updates


def test_grid_center_stays_local_and_cell_face_splits_without_extra_evidence():
    keys, budget, p = soft_voxel_updates(
        np.array([[.5, .5, .5], [1., .5, .5]]),
        np.array([1., 2.]), np.array([[1., 0.], [0., 1.]]), 1., 3.)
    np.testing.assert_array_equal(keys, [[0, 0, 0], [1, 0, 0]])
    np.testing.assert_allclose(budget, [2., 1.])
    np.testing.assert_allclose(p, [[.5, .5], [0., 1.]])
    np.testing.assert_allclose((budget[:, None] * p).sum(0), [1., 2.])


def test_spatial_split_is_continuous_across_a_hard_voxel_face():
    left = soft_voxel_updates(np.array([[1.-1e-6, .5, .5]]),
                              np.array([2.]), np.array([[.3, .7]]), 1., 3.)
    right = soft_voxel_updates(np.array([[1.+1e-6, .5, .5]]),
                               np.array([2.]), np.array([[.3, .7]]), 1., 3.)
    np.testing.assert_array_equal(left[0], right[0])
    assert np.max(np.abs(left[1] - right[1])) < 5e-6
    np.testing.assert_allclose(left[2], right[2])


def test_one_source_target_budget_stays_bounded_after_merging_neighbors():
    keys, budget, p = soft_voxel_updates(
        np.array([[.5, .5, .5], [.5, .5, .5]]),
        np.array([3., 3.]), np.array([[1., 0.], [0., 1.]]), 1., 3.)
    np.testing.assert_array_equal(keys, [[0, 0, 0]])
    np.testing.assert_allclose(budget, [3.])
    np.testing.assert_allclose(p, [[.5, .5]])

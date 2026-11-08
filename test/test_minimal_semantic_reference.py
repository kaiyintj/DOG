"""Directed checks of evaluator geometry and missing-coverage penalties."""

import numpy as np
import pytest

from semantic_mapping.offline.minimal_semantic_reference import (
    clip_triangles, evaluate_surface, render_reference, sample_surfaces,
)


def test_nearest_surface_occludes_roi_even_when_foreground_is_outside_roi():
    far = np.array([[[-1., -1., 4.], [1., -1., 4.], [0., 1., 4.]]])
    near = far * .5
    triangles = np.concatenate((far, near))
    k = np.array([[8., 0., 4.], [0., 8., 4.], [0., 0., 1.]])
    label, _, depth = render_reference(triangles, [4, 7], [0, 1], np.eye(4), k, 9, 9,
                                       [-2., -2., 3., 2., 2., 5.])
    assert depth[4, 4] == pytest.approx(2.)
    assert label[4, 4] == 255  # The table behind it must not leak through.


def test_perspective_depth_is_reciprocal_and_surface_clipping_preserves_area():
    triangle = np.array([[[-1., -1., 2.], [1., -1., 2.], [0., 2., 4.]]])
    k = np.array([[4., 0., 3.], [0., 4., 3.], [0., 0., 1.]])
    _, _, depth = render_reference(triangle, [3], [0], np.eye(4), k, 7, 7,
                                    [-10., -10., 0., 10., 10., 10.])
    # Centre ray intersects y=0 on this tilted plane at z=8/3.
    assert depth[3, 3] == pytest.approx(8 / 3)
    square = np.array([[[0., 0., 0.], [2., 0., 0.], [2., 2., 0.]],
                       [[0., 0., 0.], [2., 2., 0.], [0., 2., 0.]]])
    pieces, labels, ids = clip_triangles(square, [0, 0], [0, 0], [0., 0., -.1, 1., 1., .1])
    samples = sample_surfaces(pieces, labels, ids)
    assert samples['area_weights'].sum() == pytest.approx(1.)
    assert (samples['points_world'][:, :2] <= 1.).all()


def test_uncovered_surface_is_a_false_negative_and_other_is_scored():
    p = np.eye(8)[[4, 4, 7]]
    result = evaluate_surface(p, np.array([True, False, True]), np.array([4, 4, 7]))
    assert result['coverage'] == pytest.approx(2 / 3)
    assert result['per_class']['table']['IoU'] == .5
    assert result['per_class']['other']['IoU'] == 1.
    assert 'reference_area_m2' not in result['per_class']['other']
    assert result['NLL_on_covered'] == 0.

"""Minimal behavior checks for the experimental fixed-rule fusion."""

import numpy as np

from semantic_mapping.runtime.bounded_view_fusion import (
    BoundedViewEvidence, geometric_quality, regularize_evidence, surface_kernel,
    semantic_compatible_kernel,
)


def test_entropy_alone_cannot_raise_geometric_quality():
    logits = np.log([[.99, .01], [.55, .45]])
    from semantic_mapping.runtime.reliability_factors import compute_semantic_reliability
    _, _, semantic = compute_semantic_reliability(logits, 2, .15)
    q = geometric_quality(.36 * semantic, logits, .15)
    np.testing.assert_allclose(q, [.6, .6], atol=1e-6)


def test_dwell_cannot_overwhelm_several_other_view_cells():
    pool = BoundedViewEvidence(.1, 2)
    key = (0, 0, 0)
    for _ in range(100):
        pool.observe(key, np.array([1., 0.]), 3., [1., 0., 0.])
    for origin in ([0., 1., 0.], [-1., 0., 0.], [0., -1., 0.]):
        for _ in range(4):
            pool.observe(key, np.array([0., 1.]), 3., origin)
    alpha = pool.alpha([key])[0]
    assert alpha.argmax() == 1
    assert alpha[0] == 13.
    assert alpha.sum() <= 200.
    # New data within a saturated cell can still revise its distribution.
    pool.observe(key, np.array([0., 1.]), 3., [1., 0., 0.])
    assert pool.alpha([key])[0, 0] < alpha[0]


def test_surface_mix_preserves_support_and_constant_distribution():
    x, y = np.meshgrid(np.arange(5) * .1, np.arange(5) * .1)
    positions = np.column_stack([x.ravel(), y.ravel(), np.zeros(x.size)])
    kernel = surface_kernel(positions, .1)
    support = np.arange(1, len(positions) + 1)[:, None]
    alpha = 1. + support * np.array([.7, .3])
    result = regularize_evidence(alpha, 1., kernel)
    np.testing.assert_allclose(result, alpha, atol=1e-10)
    alpha[12] = 1. + support[12] * np.array([.4, .6])
    result = regularize_evidence(alpha, 1., kernel)
    np.testing.assert_allclose(result.sum(1), alpha.sum(1))
    assert result[12].argmax() == 0


def test_kernel_limits_transfer_across_nearby_parallel_surfaces():
    x, y = np.meshgrid(np.arange(9) * .05, np.arange(9) * .05)
    first = np.column_stack([x.ravel(), y.ravel(), np.zeros(x.size)])
    positions = np.vstack([first, first + [0., 0., .2]])
    kernel = surface_kernel(positions, .1)
    assert float(kernel[40, 81:].sum()) < .02


def test_rgb_affinity_limits_transfer_across_a_coplanar_color_edge():
    x, y = np.meshgrid(np.arange(7) * .1, np.arange(7) * .1)
    positions = np.column_stack([x.ravel(), y.ravel(), np.zeros(x.size)])
    colors = np.zeros_like(positions)
    colors[:, 0] = positions[:, 0] > .25
    plain = surface_kernel(positions, .1)
    appearance = surface_kernel(positions, .1, colors)
    across = positions[:, 0] > .25
    assert float(plain[23, across].sum()) > .1
    assert float(appearance[23, across].sum()) < .01


def test_semantic_affinity_preserves_a_confident_class_boundary():
    from scipy.sparse import csr_matrix
    spatial = csr_matrix(np.ones((4, 4)) / 4)
    probability = np.array([[1., 0.], [1., 0.], [1., 0.], [0., 1.]])
    compatible = semantic_compatible_kernel(spatial, probability)
    np.testing.assert_allclose(compatible.sum(1), 1.)
    assert compatible[3, :3].sum() == 0.
    assert compatible[3, 3] == 1.
    alpha = 1. + 20. * probability
    np.testing.assert_allclose(regularize_evidence(alpha, 1., compatible), alpha)


def test_semantic_affinity_allows_correction_without_adding_evidence():
    from scipy.sparse import csr_matrix
    spatial = csr_matrix(np.ones((4, 4)) / 4)
    probability = np.array([[1., 0.], [1., 0.], [1., 0.], [.4, .6]])
    alpha = 1. + np.array([8., 12., 16., 20.])[:, None] * probability
    compatible = semantic_compatible_kernel(spatial, probability)
    result = regularize_evidence(alpha, 1., compatible)
    assert alpha[3].argmax() == 1
    assert result[3].argmax() == 0
    np.testing.assert_allclose(result.sum(1), alpha.sum(1))

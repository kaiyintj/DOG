"""Experimental bounded view support and surface regularization, without ROS.

The pool consumes source/voxel updates already admitted by VoxelMap. Geometry
must come from observations, never the annotated evaluation mesh. This is a
fixed-rule adaptation of view balancing and spatial kernel ideas, not GLFS or
ConvBKI training. The online node continues to use VoxelMap.
"""

import numpy as np
from scipy.sparse import coo_matrix
from scipy.spatial import cKDTree

from semantic_mapping.runtime.reliability_factors import compute_semantic_reliability


def geometric_quality(reliability, logits, confidence_floor):
    """Remove entropy preference, then soften geometric quality ratios."""
    _, _, semantic = compute_semantic_reliability(
        logits, logits.shape[-1], confidence_floor)
    geometric = np.clip(np.asarray(reliability) / semantic, 0., 1.)
    return np.sqrt(geometric).astype(np.float32)


class BoundedViewEvidence:
    """Cap each viewing cell before combining cells into bounded evidence.

    Each cell keeps an updating distribution with at most four full-frame
    budgets. Repeated nearby views can revise that cell, but cannot make its
    total support grow indefinitely relative to other viewing cells.
    """

    def __init__(self, voxel_size, classes, prior=1., frame_budget=3., total=200.):
        self.voxel_size = voxel_size
        self.classes = classes
        self.prior = prior
        self.cell_budget = 4. * frame_budget
        self.total_budget = total - classes * prior
        self.cells = {}

    def observe(self, key, probability, budget, camera_origin):
        center = (np.asarray(key) + .5) * self.voxel_size
        ray = np.asarray(camera_origin) - center
        distance = float(np.linalg.norm(ray))
        azimuth = int(np.floor((np.arctan2(ray[1], ray[0]) + np.pi) / (np.pi / 4))) % 8
        elevation = int(np.clip(np.floor(
            (np.arcsin(np.clip(ray[2] / max(distance, 1e-12), -1., 1.)) + np.pi / 2)
            / (np.pi / 4)), 0, 3))
        cell = (azimuth, elevation, int(distance / .5))
        groups = self.cells.setdefault(key, {})
        evidence = groups.get(cell, np.zeros(self.classes)) + budget * probability
        evidence *= min(1., self.cell_budget / evidence.sum())
        groups[cell] = evidence

    def alpha(self, keys):
        evidence = np.array([sum(self.cells[k].values()) for k in keys])
        evidence *= np.minimum(1., self.total_budget / evidence.sum(1))[:, None]
        return self.prior + evidence


def surface_kernel(positions, voxel_size, colors=None):
    """Normalized local kernel with normal and point-to-plane affinities.

    Fit normals to measured voxel centroids within 2.5 voxels. Optional colors
    are observed RGB in [0, 1]. No annotation, reference normals or new spatial
    coverage is used. Include the central voxel for one simultaneous update.
    """
    positions = np.asarray(positions, dtype=float)
    neighbors = cKDTree(positions).query_ball_point(positions, r=2.5 * voxel_size)
    normals = np.zeros_like(positions)
    for i, indices in enumerate(neighbors):
        if len(indices) >= 3:
            local = positions[indices] - positions[indices].mean(0)
            _, vectors = np.linalg.eigh(local.T @ local)
            normals[i] = vectors[:, 0]
    rows, columns, values = [], [], []
    for i, indices in enumerate(neighbors):
        ids = np.asarray(indices)
        delta = positions[ids] - positions[i]
        normal_agreement = np.abs(normals[ids] @ normals[i]) ** 4
        plane_distance = (delta @ normals[i]) ** 2 + np.sum(delta * normals[ids], axis=1) ** 2
        weight = np.exp(-np.sum(delta ** 2, axis=1) / (2 * (1.5 * voxel_size) ** 2))
        weight *= normal_agreement * np.exp(-plane_distance / (2 * (.5 * voxel_size) ** 2))
        if colors is not None:
            weight *= np.exp(-np.sum((colors[ids] - colors[i]) ** 2, axis=1) / (2 * .15 ** 2))
        weight[ids == i] = 1.
        weight /= weight.sum()
        rows.extend([i] * len(ids))
        columns.extend(ids)
        values.extend(weight)
    return coo_matrix((values, (rows, columns)), shape=(len(positions), len(positions))).tocsr()


def regularize_evidence(alpha, prior, kernel):
    """Mix class proportions while preserving each voxel's evidence amount."""
    evidence = np.maximum(np.asarray(alpha) - prior, 0.)
    support = evidence.sum(1, keepdims=True)
    probability = evidence / np.maximum(support, 1e-12)
    regularized = .5 * probability + .5 * (kernel @ probability)
    return prior + support * regularized


def semantic_compatible_kernel(kernel, probability):
    """Discount spatial edges by squared Bhattacharyya class affinity.

    Use frozen pre-update distributions, never evaluation labels. The input
    kernel includes a positive self edge, so even a completely incompatible
    neighborhood retains a normalized row. Ambiguous distributions can still
    receive evidence from neighbors with a different most-likely class.
    """
    edges = kernel.tocoo(copy=True)
    root = np.sqrt(probability)
    affinity = np.sum(root[edges.row] * root[edges.col], axis=1) ** 2
    edges.data *= np.clip(affinity, 0., 1.)
    compatible = edges.tocsr()
    return compatible.multiply(1. / np.asarray(compatible.sum(1))).tocsr()

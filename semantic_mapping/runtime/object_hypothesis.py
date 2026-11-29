"""Object hypotheses from admitted class voxels (P2 representation variants).

With default ``HypothesisOptions`` the ranking equals ``rank_query_clusters``
without color; each option changes one step so it can be ablated alone.
"""

from dataclasses import dataclass

import numpy as np
from scipy.spatial import cKDTree


@dataclass(frozen=True)
class HypothesisOptions:
    """One flag per representation step."""

    connectivity: str = 'xy'          # 'xy': XY radius; '3d': 26-adjacent voxels
    split_oversize: bool = False      # split clusters wider than the class limit
    support: str = 'saturating'       # 'relative': evidence mass vs best cluster
    representative: str = 'centroid'  # 'member': admitted voxel nearest centroid
    ranking: str = 'utility'          # 'mass': total class evidence sum(e_i * p_i)
    voxel_size: float = 0.1
    max_split_depth: int = 4


def _components(points, radius):
    tree = cKDTree(points)
    pairs = tree.query_pairs(radius, output_type='ndarray')
    parent = np.arange(len(points))

    def find(i):
        while parent[i] != i:
            parent[i] = parent[parent[i]]
            i = parent[i]
        return i

    for a, b in pairs:
        ra, rb = find(a), find(b)
        if ra != rb:
            parent[max(ra, rb)] = min(ra, rb)
    roots = np.array([find(i) for i in range(len(points))])
    order = {}
    for i, root in enumerate(roots):
        order.setdefault(root, []).append(i)
    return list(order.values())


def _extent(points):
    return float(np.max(np.ptp(points[:, :2], axis=0)))


def _split(indices, points, limit, depth):
    """Cut along the principal XY axis into equal-width slabs no wider than limit."""
    xy = points[indices, :2]
    if len(indices) < 2 or _extent(points[indices]) <= limit or depth <= 0:
        return [indices]
    centred = xy - xy.mean(0)
    axis = np.linalg.svd(centred, full_matrices=False)[2][0]
    projection = centred @ axis
    span = float(np.ptp(projection))
    pieces = max(int(np.ceil(span / limit)), 2)
    bins = np.minimum(((projection - projection.min()) / span * pieces).astype(int),
                      pieces - 1)
    parts = []
    for b in range(pieces):
        part = [indices[i] for i in np.flatnonzero(bins == b)]
        if part:
            parts.extend(_split(part, points, limit, depth - 1))
    return parts


def rank_object_hypotheses(candidates, policy, robot_position=None, query_class_idx=None,
                           options=HypothesisOptions()):
    """Return clusters ranked by utility; fields match ``rank_query_clusters``."""
    diagnostics = {'cluster_count': 0, 'oversize_rejected': 0, 'oversize_split': 0}
    if not candidates:
        return [], diagnostics
    candidates = sorted(candidates, key=lambda item: float(item['score']),
                        reverse=True)[:max(policy.query_max_candidates, 1)]
    points = np.asarray([item['pos'] for item in candidates], dtype=np.float64)
    if options.connectivity == '3d':
        groups = _components(points, options.voxel_size * np.sqrt(3.0) * 1.01)
    else:
        groups = _components(points[:, :2], policy.query_cluster_radius_m)
    diagnostics['cluster_count'] = len(groups)
    limit = None
    if query_class_idx is not None and query_class_idx < len(policy.query_class_max_extent_m):
        limit = policy.query_class_max_extent_m[query_class_idx]

    kept = []
    for indices in groups:
        if limit is not None and _extent(points[indices]) > limit:
            if not options.split_oversize:
                diagnostics['oversize_rejected'] += 1
                continue
            diagnostics['oversize_split'] += 1
            parts = _split(indices, points, limit, options.max_split_depth)
        else:
            parts = [indices]
        for part in parts:
            evidence = sum(candidates[i]['evidence'] for i in part)
            if len(part) < policy.query_cluster_min_voxels:
                continue
            if evidence < policy.query_cluster_min_evidence:
                continue
            if limit is not None and _extent(points[part]) > limit:
                continue
            kept.append((part, evidence))

    best_evidence = max((e for _, e in kept), default=0.0)
    ranked = []
    for part, total_evidence in kept:
        cluster = [candidates[i] for i in part]
        cluster_points = points[part]
        weights = np.asarray([min(item['evidence'], 10.0) for item in cluster])
        scores = np.asarray([item['score'] for item in cluster])
        semantic = 0.8 * float(np.average(scores, weights=weights)) + 0.2 * float(scores.max())
        if options.support == 'relative':
            support = float(np.log1p(total_evidence) / np.log1p(best_evidence))
        else:
            support = min(np.log1p(total_evidence) / np.log(31.0), 1.0)
        centroid = np.average(cluster_points, axis=0, weights=weights)
        position = centroid
        if options.representative == 'member':
            position = cluster_points[int(np.argmin(
                np.linalg.norm(cluster_points - centroid, axis=1)))]
        distance = 0.0
        if robot_position is not None:
            distance = float(np.linalg.norm(position[:2] - np.asarray(robot_position)[:2]))
        ranked.append({
            'key': max(cluster, key=lambda item: item['score'])['key'],
            'pos': position.astype(np.float32),
            'score': semantic, 'semantic_score': semantic,
            'voxel_count': len(cluster), 'evidence': total_evidence,
            'utility': (semantic + policy.query_cluster_support_weight * support
                        - policy.query_distance_weight * distance),
            'class_mass': float(sum(item['evidence'] * item['score'] for item in cluster)),
            'voxel_keys': tuple(item['key'] for item in cluster),
        })
    rank_key = 'class_mass' if options.ranking == 'mass' else 'utility'
    ranked.sort(key=lambda item: item[rank_key], reverse=True)
    return ranked, diagnostics

"""Frozen spatial cluster ranking for cached object retrieval evidence."""

from dataclasses import dataclass

import numpy as np
from scipy.spatial import cKDTree


@dataclass(frozen=True)
class QueryClusterPolicy:
    """Evidence, extent, color and distance rules for ranking spatial instances."""

    query_max_candidates: int
    query_cluster_radius_m: float
    query_cluster_min_voxels: int
    query_cluster_min_evidence: float
    query_class_max_extent_m: tuple
    query_cluster_support_weight: float
    query_distance_weight: float


def rank_query_clusters(candidates, policy, robot_position=None, query_class_idx=None):
    """Rank cached evidence using the frozen retrieval baseline."""
    diagnostics = {'cluster_count': 0}
    if not candidates:
        return [], diagnostics

    candidates = sorted(candidates, key=lambda item: item['score'], reverse=True)[
        :max(policy.query_max_candidates, 1)]
    positions = np.asarray([item['pos'][:2] for item in candidates])
    tree = cKDTree(positions)
    neighborhoods = tree.query_ball_point(positions, policy.query_cluster_radius_m)
    visited = np.zeros(len(candidates), dtype=bool)
    clusters = []

    for seed in range(len(candidates)):
        if visited[seed]:
            continue
        stack = [seed]
        visited[seed] = True
        indices = []
        while stack:
            current = stack.pop()
            indices.append(current)
            for neighbor in neighborhoods[current]:
                if not visited[neighbor]:
                    visited[neighbor] = True
                    stack.append(neighbor)
        clusters.append(indices)

    diagnostics['cluster_count'] = len(clusters)
    ranked_clusters = []
    for indices in clusters:
        cluster = [candidates[index] for index in indices]
        total_evidence = sum(item['evidence'] for item in cluster)
        if len(cluster) < policy.query_cluster_min_voxels:
            continue
        if total_evidence < policy.query_cluster_min_evidence:
            continue

        cluster_positions = np.asarray([item['pos'] for item in cluster])
        horizontal_extent = float(np.max(
            np.ptp(cluster_positions[:, :2], axis=0)))
        if (
            query_class_idx is not None
            and query_class_idx < len(policy.query_class_max_extent_m)
            and horizontal_extent > policy.query_class_max_extent_m[query_class_idx]
        ):
            continue

        evidence_weights = np.asarray([
            min(item['evidence'], 10.0) for item in cluster
        ], dtype=np.float64)
        scores = np.asarray([item['score'] for item in cluster])
        semantic_score = 0.8 * float(np.average(scores, weights=evidence_weights))
        semantic_score += 0.2 * float(np.max(scores))
        support = min(np.log1p(total_evidence) / np.log(31.0), 1.0)
        centroid = np.average(
            cluster_positions,
            axis=0,
            weights=evidence_weights,
        )
        distance = 0.0
        if robot_position is not None:
            distance = float(np.linalg.norm(centroid[:2] - robot_position[:2]))
        utility = (
            semantic_score
            + policy.query_cluster_support_weight * support
            - policy.query_distance_weight * distance
        )
        ranked_clusters.append({
            'pos': centroid.astype(np.float32),
            'score': semantic_score,
            'voxel_count': len(cluster),
            'evidence': total_evidence,
            'utility': utility,
            'voxel_keys': tuple(item['key'] for item in cluster),
        })
    ranked_clusters.sort(key=lambda item: item['utility'], reverse=True)
    return ranked_clusters, diagnostics

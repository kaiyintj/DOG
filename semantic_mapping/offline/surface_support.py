"""Single offline candidate: geometric surface support within a source/voxel.

Geometry alone defines components. Only the frame posterior is replaced;
coordinates, point count, original quality and all temporal budgets stay intact.
"""
from collections import defaultdict
import time

import numpy as np
from scipy.spatial import cKDTree

from semantic_mapping.runtime.voxel_map import VoxelMap


RULE = {'normal_neighbors': 8, 'max_curvature': .1, 'normal_second_eigen_min_m2': 1e-10,
        'connection_radius_voxels': .5, 'normal_angle_deg': 30.,
        'plane_residual_voxels': .2, 'support_cap': 3}


def normalize_surface_support(points, sensor_points, logits, reliability, voxel_size=.1):
    """Return deployable grouping, posterior-only replacement and measured cost."""
    started = time.perf_counter()
    points = np.asarray(points, dtype=np.float32)
    geometry = np.asarray(sensor_points, dtype=np.float64)
    logits = np.asarray(logits, dtype=np.float32)
    q = np.clip(np.asarray(reliability, dtype=np.float64), 0., 1.)
    p = VoxelMap.softmax(logits)
    count = len(points)
    keys = np.floor(points / voxel_size).astype(np.int64)
    tree = cKDTree(geometry)
    normals = np.zeros((count, 3), dtype=np.float64)
    normal_valid = np.zeros(count, dtype=bool)
    neighbors = np.empty((0, 0), dtype=np.int64)
    if count >= 3:
        _, neighbors = tree.query(geometry, k=min(RULE['normal_neighbors'], count))
        local = geometry[neighbors]
        local -= local.mean(axis=1, keepdims=True)
        covariance = np.einsum('nki,nkj->nij', local, local) / neighbors.shape[1]
        eigenvalues, eigenvectors = np.linalg.eigh(covariance)
        normals = eigenvectors[:, :, 0]
        normal_valid = ((eigenvalues[:, 1] > RULE['normal_second_eigen_min_m2'])
                        & (eigenvalues[:, 0] / np.maximum(eigenvalues.sum(1), 1e-20)
                           <= RULE['max_curvature']))
    pairs = tree.query_pairs(voxel_size * RULE['connection_radius_voxels'], output_type='ndarray')
    if len(pairs):
        a, b = pairs.T
        displacement = geometry[b] - geometry[a]
        keep = ((keys[a] == keys[b]).all(1) & normal_valid[a] & normal_valid[b]
                & (abs(np.einsum('ij,ij->i', normals[a], normals[b]))
                   >= np.cos(np.deg2rad(RULE['normal_angle_deg'])))
                & (abs(np.einsum('ij,ij->i', displacement, normals[a]))
                   <= voxel_size * RULE['plane_residual_voxels'])
                & (abs(np.einsum('ij,ij->i', displacement, normals[b]))
                   <= voxel_size * RULE['plane_residual_voxels']))
        edges = pairs[keep]
    else:
        edges = pairs
    parent = np.arange(count)

    def root(i):
        while parent[i] != i:
            parent[i] = parent[parent[i]]
            i = parent[i]
        return i

    for a, b in edges:
        ra, rb = root(a), root(b)
        parent[max(ra, rb)] = min(ra, rb)
    components = np.asarray([root(i) for i in range(count)], dtype=np.int64)
    groups = defaultdict(list)
    for i, key in enumerate(keys):
        groups[tuple(key)].append(i)
    result_logits = logits.copy()
    voxel_keys, original, normalized, reweighted, differences = [], [], [], [], []
    component_counts, raw_support, capped_support = [], [], []
    for key, values in groups.items():
        ids = np.asarray(values)
        if q[ids].sum() <= 1e-9:
            continue
        old = np.average(p[ids], axis=0, weights=q[ids])
        weights = q[ids].copy()
        _, component, sizes = np.unique(components[ids], return_inverse=True, return_counts=True)
        ratios = np.minimum(sizes, RULE['support_cap']) / sizes
        changed_support = float(ratios.max() - ratios.min()) > 1e-12
        if changed_support:
            weights *= ratios[component]
            new = np.average(p[ids], axis=0, weights=weights)
            # Broadcast the desired posterior while preserving every original q.
            result_logits[ids] = np.log(new).astype(np.float32)
        else:
            new = old.copy()
        voxel_keys.append(key)
        original.append(old)
        normalized.append(new)
        reweighted.append(changed_support)
        differences.append(float(abs(old - new).max()))
        component_counts.append(len(sizes))
        raw_support.append(float(q[ids].sum()))
        capped_support.append(float(weights.sum()))
    arrays = {'logits': result_logits, 'components': components,
              'normal_valid': normal_valid, 'voxel_keys': np.asarray(voxel_keys, dtype=np.int64),
              'original_probability': np.asarray(original), 'normalized_probability': np.asarray(normalized),
              'support_reweighted': np.asarray(reweighted), 'max_probability_difference': np.asarray(differences),
              'surface_count': np.asarray(component_counts), 'raw_support': np.asarray(raw_support),
              'normalized_support': np.asarray(capped_support)}
    arrays['stats'] = {'points': count, 'normal_valid_points': int(normal_valid.sum()),
                       'voxel_events': len(voxel_keys), 'surface_groups': int(len(np.unique(components))),
                       'multi_surface_events': int((arrays['surface_count'] > 1).sum()),
                       'support_reweighted_events': int(arrays['support_reweighted'].sum()),
                       'probability_changed_events_1e_6': int((arrays['max_probability_difference'] > 1e-6).sum()),
                       'grouping_seconds': float(time.perf_counter() - started),
                       'accounted_array_bytes': int(sum(a.nbytes for a in arrays.values() if isinstance(a, np.ndarray))
                                                   + normals.nbytes + pairs.nbytes + neighbors.nbytes + geometry.nbytes)}
    return arrays

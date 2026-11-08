"""Prepare partial scene-surface label candidates from recorded geometric endpoints."""

import argparse
from collections import Counter, defaultdict
import json
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation

from semantic_mapping.offline.static_geometry import load_dae_triangles, pose_matrix
from semantic_mapping.runtime.semantic_profile import open_profile


KITCHEN_ROI = (5.4, -.4, -.15, 7.8, 3.4, 1.6)


def alignment_matrix(recording):
    """Use the recorded, synchronized rigid world-from-odom alignment."""
    alignment = recording['alignment']
    if abs(alignment['truth']['stamp'] - alignment['estimate']['stamp']) > .1:
        raise ValueError('World/odom alignment is not synchronized')
    matrices = []
    for name, frame in (('truth', 'world'), ('estimate', 'odom')):
        pose = alignment[name]
        if pose['frame'] != frame:
            raise ValueError(f'Expected {frame} alignment pose')
        matrix = np.eye(4)
        matrix[:3, :3] = Rotation.from_quat(pose['orientation']).as_matrix()
        matrix[:3, 3] = pose['position']
        matrices.append(matrix)
    return matrices[0] @ np.linalg.inv(matrices[1])


def transform_points(points, matrix):
    """Transform geometry without changing the runtime's recorded map inputs."""
    return np.asarray(points) @ matrix[:3, :3].T + matrix[:3, 3]


def triangle_distances(point, triangles):
    """Return exact point-to-triangle distances, including edges and degeneracies."""
    a, b, c = triangles[:, 0], triangles[:, 1], triangles[:, 2]
    squared = []
    for start, end in ((a, b), (b, c), (c, a)):
        edge = end - start
        length = np.einsum('ij,ij->i', edge, edge)
        fraction = np.einsum('ij,ij->i', point - start, edge) / np.maximum(length, 1e-30)
        closest = start + np.clip(fraction, 0., 1.)[:, None] * edge
        squared.append(np.sum((point - closest) ** 2, axis=1))
    ab, ac = b - a, c - a
    normal = np.cross(ab, ac)
    norm = np.sum(normal ** 2, axis=1)
    projected = point - normal * (
        np.einsum('ij,ij->i', point - a, normal) / np.maximum(norm, 1e-30))[:, None]
    offset = projected - a
    d00 = np.sum(ab ** 2, axis=1)
    d01 = np.sum(ab * ac, axis=1)
    d11 = np.sum(ac ** 2, axis=1)
    d20 = np.sum(offset * ab, axis=1)
    d21 = np.sum(offset * ac, axis=1)
    denominator = d00 * d11 - d01 ** 2
    u = (d11 * d20 - d01 * d21) / np.maximum(denominator, 1e-30)
    v = (d00 * d21 - d01 * d20) / np.maximum(denominator, 1e-30)
    inside = (norm > 1e-20) & (u >= 0) & (v >= 0) & (u + v <= 1)
    squared.append(np.where(inside, np.sum((point - projected) ** 2, axis=1), np.inf))
    return np.sqrt(np.min(squared, axis=0))


class SurfaceIndex:
    """Find nearby triangles exactly using conservative centroid-radius buckets."""

    def __init__(self, triangles, labels, spheres=()):
        self.triangles = np.asarray(triangles, dtype=float).reshape(-1, 3, 3)
        self.labels = np.asarray(labels, dtype=int)
        self.spheres = spheres
        self.minimum = self.triangles.min(axis=1)
        self.maximum = self.triangles.max(axis=1)
        centers = self.triangles.mean(axis=1)
        radii = np.linalg.norm(self.triangles - centers[:, None, :], axis=2).max(axis=1)
        bins = np.ceil(np.log2(np.maximum(radii, 1e-6))).astype(int)
        self.buckets = []
        for value in np.unique(bins):
            indices = np.flatnonzero(bins == value)
            self.buckets.append((cKDTree(centers[indices]), indices, radii[indices].max()))

    def match(self, point, tolerance, margin):
        """Require a known nearest class and a separation from other scene classes."""
        chunks = [indices[tree.query_ball_point(point, radius + tolerance + 1e-10)]
                  for tree, indices, radius in self.buckets]
        indices = np.concatenate(chunks) if chunks else np.array([], dtype=int)
        best_by_class = {}
        if len(indices):
            outside = np.maximum(np.maximum(self.minimum[indices] - point,
                                            point - self.maximum[indices]), 0.)
            indices = indices[np.linalg.norm(outside, axis=1) <= tolerance + 1e-10]
        if len(indices):
            distances = triangle_distances(point, self.triangles[indices])
            best_by_class.update({int(label): float(np.min(
                distances[self.labels[indices] == label])) for label in np.unique(
                    self.labels[indices])})
        for center, radius, label in self.spheres:
            distance = abs(float(np.linalg.norm(point - center)) - radius)
            if distance <= tolerance:
                best_by_class[label] = min(distance, best_by_class.get(label, np.inf))
        if not best_by_class:
            return -1, np.inf, 'off_surface'
        best = sorted((distance, label) for label, distance in best_by_class.items())
        distance, label = best[0]
        if distance > tolerance:
            return -1, distance, 'off_surface'
        if label < 0:
            return -1, distance, 'unmapped_scene_object'
        # Search beyond tolerance by margin in the caller so an almost-equally
        # close, different surface is not hidden by the acceptance threshold.
        if len(best) > 1 and best[1][0] - distance < margin:
            return -1, distance, 'class_boundary'
        return label, distance, 'known_surface'


def load_scene_surfaces(case, roi, padding):
    """Load actual SDF poses/scales; retain nearby unmapped objects as competitors."""
    world_path = Path(case['world_path'])
    models = world_path.parent.parent / 'models'
    world = ET.parse(world_path).getroot().find('world')
    profile = open_profile(case['ontology_profile'])
    mapping = {entry['gazebo_model']: profile.classes.index(entry['class'])
               for entry in case['targets']}
    mapping.update({'FloorB_01_001': profile.classes.index('floor'),
                    'HouseWallB_01_001': profile.classes.index('wall')})
    cache = {}
    geometry = {'visual': [], 'collision': []}
    labels = {'visual': [], 'collision': []}
    spheres = {'visual': [], 'collision': []}
    references = []
    lower, upper = np.asarray(roi[:3]) - padding, np.asarray(roi[3:]) + padding
    for model in world.findall('model'):
        uri = model.findtext('include/uri')
        if not uri:
            raise ValueError(f'Unsupported inline scene model: {model.get("name")}')
        asset = models / uri.removeprefix('model://')
        sdf = ET.parse(asset / 'model.sdf').getroot().find('model')
        model_transform = (pose_matrix(np.fromstring(
            model.findtext('pose', '0 0 0 0 0 0'), sep=' ')) @ pose_matrix(np.fromstring(
                model.findtext('include/pose', '0 0 0 0 0 0'), sep=' ')) @ pose_matrix(
                    np.fromstring(sdf.findtext('pose', '0 0 0 0 0 0'), sep=' ')))
        counts = {}
        sphere_counts = {}
        sources = []
        for kind in geometry:
            chunks = []
            for link in sdf.findall('link'):
                link_transform = model_transform @ pose_matrix(np.fromstring(
                    link.findtext('pose', '0 0 0 0 0 0'), sep=' '))
                for part in link.findall(kind):
                    matrix = link_transform @ pose_matrix(np.fromstring(
                        part.findtext('pose', '0 0 0 0 0 0'), sep=' '))
                    mesh = part.find('geometry/mesh')
                    if mesh is None:
                        sphere = part.find('geometry/sphere')
                        if sphere is None:
                            raise ValueError(
                                f'Unsupported {kind} primitive: {model.get("name")}')
                        radius = float(sphere.findtext('radius'))
                        center = matrix[:3, 3]
                        if np.all(center + radius >= lower) and np.all(center - radius <= upper):
                            spheres[kind].append(
                                (center, radius, mapping.get(model.get('name'), -1)))
                            sphere_counts[kind] = sphere_counts.get(kind, 0) + 1
                        continue
                    path = models / mesh.findtext('uri').removeprefix('model://')
                    if path not in cache:
                        cache[path] = load_dae_triangles(path)
                    scale = np.fromstring(mesh.findtext('scale', '1 1 1'), sep=' ')
                    triangles = transform_points(
                        cache[path].reshape(-1, 3) * scale, matrix).reshape(-1, 3, 3)
                    selected = ((triangles.max(axis=1) >= lower).all(axis=1)
                                & (triangles.min(axis=1) <= upper).all(axis=1))
                    if np.any(selected):
                        chunks.append(triangles[selected])
                        sources.append(str(path))
            if chunks:
                triangles = np.concatenate(chunks)
                geometry[kind].append(triangles)
                labels[kind].extend([mapping.get(model.get('name'), -1)] * len(triangles))
                counts[kind] = len(triangles)
        if counts or sphere_counts:
            references.append({'model': model.get('name'), 'asset': str(asset),
                               'class_id': mapping.get(model.get('name'), -1),
                               'triangles': counts, 'spheres': sphere_counts,
                               'mesh_files': sorted(set(sources))})
    indices = {}
    for kind, chunks in geometry.items():
        triangles = np.concatenate(chunks) if chunks else np.empty((0, 3, 3))
        indices[kind] = SurfaceIndex(triangles, labels[kind], spheres[kind])
    return indices, references


def associate_endpoints(points, indices, tolerance=.05, margin=.02):
    """Use geometry only; require visual/collision agreement at every endpoint."""
    labels = np.full(len(points), -1, dtype=np.int16)
    distances = np.full(len(points), np.inf)
    reasons = []
    for number, point in enumerate(points):
        matches = [index.match(point, tolerance + margin, margin)
                   for index in indices.values()]
        accepted = (all(value[2] == 'known_surface' and value[1] <= tolerance
                        for value in matches)
                    and len({value[0] for value in matches}) == 1)
        if accepted:
            labels[number] = matches[0][0]
            distances[number] = max(value[1] for value in matches)
            reasons.append('known_surface_agreement')
        elif all(value[2] == 'known_surface' for value in matches):
            reasons.append('visual_collision_disagreement_or_distance')
        else:
            reasons.append(next(value[2] for value in matches if value[2] != 'known_surface'))
        if number and number % 10000 == 0:
            print(f'Geometry association: {number}/{len(points)}', flush=True)
    return labels, distances, reasons


def voxel_reference(points, labels, distances, voxel_size):
    """Keep mixed and unresolved voxels, with a strict unanimous candidate mask."""
    keys, inverse = np.unique(np.floor(points / voxel_size).astype(np.int64),
                              axis=0, return_inverse=True)
    class_ids = np.full(len(keys), -1, dtype=np.int16)
    counts = np.bincount(inverse)
    unresolved = np.bincount(inverse, weights=(labels < 0)).astype(int)
    mixed = np.zeros(len(keys), dtype=bool)
    mean_distance = np.zeros(len(keys))
    groups = defaultdict(list)
    for index, voxel in enumerate(inverse):
        groups[int(voxel)].append(index)
    for voxel, values in groups.items():
        values = np.asarray(values)
        known = np.unique(labels[values][labels[values] >= 0])
        mixed[voxel] = len(known) > 1
        if len(known) == 1 and unresolved[voxel] == 0:
            class_ids[voxel] = known[0]
            mean_distance[voxel] = np.mean(distances[values])
    return {'voxel_keys': keys, 'class_ids': class_ids, 'valid_mask': class_ids >= 0,
            'unique_endpoint_count': counts, 'unresolved_endpoint_count': unresolved,
            'mixed_class_mask': mixed, 'mean_surface_distance_m': mean_distance}


def plot_reference(output, reference, matrix, indices, roi, profile):
    """Preview reference labels and explicit excluded geometry in two projections."""
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt

    points = transform_points((reference['voxel_keys'] + .5) * reference['voxel_size'], matrix)
    fig, axes = plt.subplots(1, 2, figsize=(12, 5), constrained_layout=True)
    mesh = indices['visual'].triangles
    stride = max(1, len(mesh) // 12000)
    for ax, dimensions in zip(axes, ((0, 1), (0, 2))):
        centers = mesh[::stride].mean(axis=1)
        ax.scatter(centers[:, dimensions[0]], centers[:, dimensions[1]],
                   c='#bbbbbb', s=1, alpha=.2, label='Scene surfaces')
        for label in np.unique(reference['class_ids']):
            selected = reference['class_ids'] == label
            color = '#555555' if label < 0 else np.asarray(profile.colors[label]) / 255
            name = 'Excluded / unresolved' if label < 0 else profile.classes[label]
            ax.scatter(points[selected, dimensions[0]], points[selected, dimensions[1]],
                       s=5, c=[color], label=f'{name} ({int(selected.sum())})', alpha=.8)
        ax.set(xlim=(roi[0], roi[3]), ylim=(roi[dimensions[1]], roi[dimensions[1] + 3]),
               xlabel='World x (m)', ylabel=f'World {"y" if dimensions[1] == 1 else "z"} (m)')
        ax.set_aspect('equal')
        ax.grid(alpha=.2)
    axes[1].legend(fontsize=8, loc='upper left')
    fig.suptitle('Partial scene-surface label candidates: visual/collision agreement')
    fig.savefig(output / 'reference_preview.png', dpi=180)
    plt.close(fig)


def prepare(run_directory, output, roi=KITCHEN_ROI, tolerance=.05, margin=.02):
    """Build a read-only-input reference package and retain uncertainty explicitly."""
    run_directory, output = Path(run_directory).resolve(), Path(output).resolve()
    if tolerance <= 0 or margin < 0 or np.any(np.asarray(roi[:3]) >= np.asarray(roi[3:])):
        raise ValueError('Invalid ROI or surface-association thresholds')
    if output.exists() and any(output.iterdir()):
        raise ValueError('Output must be new or empty')
    output.mkdir(parents=True, exist_ok=True)
    recording = json.loads((run_directory / 'result.json').read_text())
    parameters = json.loads((run_directory / 'fusion_trace/parameters.json').read_text())
    if parameters['ontology_profile'] != 'indoor7':
        raise ValueError('This local reference is scoped to the Small House indoor7 scene')
    profile = open_profile('indoor7')
    matrix = alignment_matrix(recording['recording'])
    trace = run_directory / 'fusion_trace'
    events = [json.loads(line) for line in (trace / 'events.jsonl').read_text().splitlines()]
    observations = [event for event in events if event['event'] == 'observation']
    chunks = []
    for event in observations:
        with np.load(trace / event['file'], allow_pickle=False) as data:
            points = np.asarray(data['points'], dtype=np.float32)
        if not np.isfinite(points).all():
            raise ValueError(f'Nonfinite geometry: {event["file"]}')
        world = transform_points(points, matrix)
        selected = ((world >= roi[:3]).all(axis=1) & (world <= roi[3:]).all(axis=1))
        if np.any(selected):
            chunks.append(points[selected])
    if not chunks:
        raise ValueError('No recorded endpoints in the fixed ROI')
    points = np.unique(np.concatenate(chunks), axis=0)
    indices, models = load_scene_surfaces(recording['case'], roi, tolerance + margin)
    print(f'Local unique endpoints: {len(points)}; scene models: {len(models)}', flush=True)
    labels, distances, reasons = associate_endpoints(
        transform_points(points, matrix), indices, tolerance, margin)
    reference = voxel_reference(points, labels, distances, parameters['voxel_size'])
    reference['voxel_size'] = parameters['voxel_size']
    reference['world_from_odom'] = matrix
    np.savez_compressed(output / 'reference_labels.npz', **reference)
    valid = reference['valid_mask']
    metadata = {
        'scope': 'partial_scene_surface_association_candidates', 'input': str(run_directory),
        'ontology_profile': 'indoor7', 'classes': list(profile.classes),
        'roi_world_xyz': list(roi), 'voxel_size': parameters['voxel_size'],
        'reference_frame': 'odom', 'world_from_odom': matrix.tolist(),
        'surface_tolerance_m': tolerance, 'different_class_margin_m': margin,
        'label_rule': 'visual and collision surfaces agree; all unique recorded endpoints '
                      'in a voxel have the same known class; unresolved/mixed voxels excluded',
        'reference_domain': 'union of recorded local endpoints, not all scene surface voxels',
        'predictions_used_for_labels': False, 'source_world': recording['case']['world_path'],
        'models': models, 'recorded_observations': len(observations),
        'unique_local_endpoints': len(points),
        'endpoint_association_counts': dict(Counter(reasons)),
        'reference_voxels': len(valid), 'valid_candidate_voxels': int(valid.sum()),
        'excluded_voxels': int((~valid).sum()),
        'mixed_class_voxels': int(reference['mixed_class_mask'].sum()),
        'candidate_counts_by_class': {profile.classes[int(label)]: int(count)
                                      for label, count in zip(*np.unique(
                                          reference['class_ids'][valid], return_counts=True))},
        'recorded_max_robot_alignment_error_m': recording['recording'].get(
            'max_robot_alignment_error_m'),
        'strict_pointwise_semantic_gt': False,
        'limitations': ['Surface proximity and recorded pose are geometric proxies.',
                        'Raw LiDAR rays and per-frame camera geometry are absent from run_04.',
                        'Excluded and unobserved scene regions are outside this reference.',
                        'A local preview review cannot establish full-scene semantic accuracy.'],
    }
    (output / 'reference_metadata.json').write_text(
        json.dumps(metadata, indent=2, ensure_ascii=False, allow_nan=False) + '\n')
    plot_reference(output, reference, matrix, indices, roi, profile)
    (output / 'README.md').write_text(
        '# 厨房局部几何参考与纠错样本检查\n\n'
        f'输入：`{run_directory}`。固定世界坐标 ROI：{tuple(roi)}。\n\n'
        '标签仅使用场景模型、视觉/碰撞表面与记录点的几何位置，不读取 logits 或可靠度。'
        '参考域为这条记录在局部区域的观测端点并集，不是完整场景表面。\n\n'
        f'共 {len(valid)} 个体素，{int(valid.sum())} 个同类表面一致候选，'
        f'{int((~valid).sum())} 个未解析或混合体素保留并排除。'
        '类别、距离阈值、全部几何来源与限制见 reference_metadata.json。\n\n'
        '![局部参考](reference_preview.png)\n\n'
        '这是独立于预测的局部几何参考候选；表面近邻匹配和位姿误差仍可能影响标签，'
        '不能直接作为严格逐点真值或正式全图 mIoU。\n')
    return metadata


def main():
    """Expose reference preparation without ROS, model inference or Gazebo startup."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('run_directory', type=Path)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--roi', type=float, nargs=6, default=KITCHEN_ROI,
                        metavar=('XMIN', 'YMIN', 'ZMIN', 'XMAX', 'YMAX', 'ZMAX'))
    parser.add_argument('--surface-tolerance', type=float, default=.05)
    parser.add_argument('--class-margin', type=float, default=.02)
    args = parser.parse_args()
    metadata = prepare(args.run_directory, args.output, args.roi,
                       args.surface_tolerance, args.class_margin)
    print(json.dumps({key: metadata[key] for key in (
        'reference_voxels', 'valid_candidate_voxels', 'candidate_counts_by_class',
        'strict_pointwise_semantic_gt')}, indent=2, ensure_ascii=False))


if __name__ == '__main__':
    main()

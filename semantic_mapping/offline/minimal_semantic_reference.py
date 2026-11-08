"""Independent local visual-surface labels; no prediction or runtime ROS inputs.

This evaluator deliberately keeps mixed surface samples rather than selecting
only voxels on which a mapping method happened to produce a prediction.
"""

from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np
import yaml

from semantic_mapping.offline.static_geometry import load_dae_triangles, pose_matrix


REFERENCE_MANIFEST = yaml.safe_load((Path(__file__).resolve().parents[2]
                                    / 'config/benchmark/kitchen_semantic_reference.yaml').read_text())
REFERENCE_CLASSES = REFERENCE_MANIFEST['classes']
KITCHEN_INSTANCES = REFERENCE_MANIFEST['instances']


def transform(points, matrix):
    return np.asarray(points) @ matrix[:3, :3].T + matrix[:3, 3]


def clip_polygon(polygon, axis, bound, greater):
    """Clip a convex polygon against one axis-aligned half-space."""
    result = []
    for a, b in zip(polygon, np.roll(polygon, -1, axis=0)):
        da, db = a[axis] - bound, b[axis] - bound
        ia, ib = (da >= 0, db >= 0) if greater else (da <= 0, db <= 0)
        if ia:
            result.append(a)
        if ia != ib:
            result.append(a + (b - a) * da / (da - db))
    return np.asarray(result).reshape(-1, 3)


def clip_triangles(triangles, labels, instances, roi):
    """Produce exact local surface pieces, including large floor/wall triangles."""
    pieces, classes, ids = [], [], []
    for triangle, label, instance in zip(triangles, labels, instances):
        polygon = triangle
        for axis in range(3):
            for bound, greater in ((roi[axis], True), (roi[axis + 3], False)):
                if not len(polygon):
                    break
                polygon = clip_polygon(polygon, axis, bound, greater)
        for i in range(1, len(polygon) - 1):
            piece = polygon[[0, i, i + 1]]
            if np.linalg.norm(np.cross(piece[1] - piece[0], piece[2] - piece[0])) > 1e-12:
                pieces.append(piece)
                classes.append(label)
                ids.append(instance)
    return (np.asarray(pieces).reshape(-1, 3, 3), np.asarray(classes, dtype=np.int16),
            np.asarray(ids, dtype=np.int16))


def load_local_visuals(world_path, context):
    """Reuse actual SDF/COLLADA transforms, retaining local occluding objects.

    context contains both the cameras and the reference ROI. Any occluder on
    the segment between a camera and a reference surface must intersect it.
    Only the small kitchen registry is annotated; other context is explicit.
    """
    world_path = Path(world_path)
    models = world_path.parent.parent / 'models'
    world = ET.parse(world_path).getroot().find('world')
    cache, chunks, labels, instances, registry = {}, [], [], [], []
    class_ids = {name: number for number, name in REFERENCE_CLASSES.items()}
    lower, upper = np.asarray(context[:3]), np.asarray(context[3:])
    for model in world.findall('model'):
        asset = models / model.findtext('include/uri').removeprefix('model://')
        sdf = ET.parse(asset / 'model.sdf').getroot().find('model')

        def pose(node):
            return pose_matrix(np.fromstring(node.findtext('pose', '0 0 0 0 0 0'), sep=' '))

        base = pose(model) @ pose(model.find('include')) @ pose(sdf)
        local, paths = [], []
        for link in sdf.findall('link'):
            for visual in link.findall('visual'):
                matrix = base @ pose(link) @ pose(visual)
                mesh = visual.find('geometry/mesh')
                if mesh is None:
                    # Existing nonmesh objects are spheres outside this kitchen.
                    sphere = visual.find('geometry/sphere')
                    if sphere is None:
                        raise ValueError(f'Unsupported visual: {model.get("name")}')
                    radius = float(sphere.findtext('radius'))
                    if np.all(matrix[:3, 3] + radius >= lower) and np.all(matrix[:3, 3] - radius <= upper):
                        raise ValueError('Local sphere needs an explicit visual representation')
                    continue
                path = models / mesh.findtext('uri').removeprefix('model://')
                if path not in cache:
                    cache[path] = load_dae_triangles(path)
                scale = np.fromstring(mesh.findtext('scale', '1 1 1'), sep=' ')
                triangles = transform(cache[path].reshape(-1, 3) * scale, matrix).reshape(-1, 3, 3)
                selected = ((triangles.max(1) >= lower).all(1) & (triangles.min(1) <= upper).all(1))
                if selected.any():
                    local.append(triangles[selected])
                    paths.append(str(path))
        if not local:
            continue
        name = model.get('name')
        class_name = KITCHEN_INSTANCES.get(name, 'other')
        triangles = np.concatenate(local)
        index = len(registry)
        chunks.append(triangles)
        labels.extend([class_ids[class_name]] * len(triangles))
        instances.extend([index] * len(triangles))
        registry.append({'instance_id': index, 'model': name, 'class': class_name,
                         'definition': 'actual visual triangles; not AABB or collision hull',
                         'kitchen_annotation': name in KITCHEN_INSTANCES,
                         'visual_triangles_in_context': len(triangles),
                         'visual_bounds': [triangles.min((0, 1)).tolist(), triangles.max((0, 1)).tolist()],
                         'mesh_files': sorted(set(paths))})
    return (np.concatenate(chunks), np.asarray(labels, dtype=np.int16),
            np.asarray(instances, dtype=np.int16), registry)


def render_reference(triangles, labels, instances, world_from_camera, camera_matrix,
                     height, width, roi, near=.02, far=20.):
    """Two-sided pinhole z-buffer with perspective-correct depth and near clipping.

    Pixels use their integer CameraInfo coordinates. Outside-ROI nearest hits
    occlude the ROI but remain ignored (255). No learned mask enters rendering.
    """
    camera_from_world = np.linalg.inv(world_from_camera)
    camera_triangles = transform(triangles.reshape(-1, 3), camera_from_world).reshape(-1, 3, 3)
    depth = np.full((height, width), np.inf)
    class_image = np.full((height, width), 255, dtype=np.uint8)
    instance_image = np.full((height, width), -1, dtype=np.int16)
    roi = np.asarray(roi)
    for triangle, label, instance in zip(camera_triangles, labels, instances):
        polygon = clip_polygon(triangle, 2, near, True)
        polygon = clip_polygon(polygon, 2, far, False)
        for i in range(1, len(polygon) - 1):
            vertices = polygon[[0, i, i + 1]]
            image = vertices @ camera_matrix.T
            image = image[:, :2] / image[:, 2:]
            lo = np.maximum(np.ceil(image.min(0)).astype(int), [0, 0])
            hi = np.minimum(np.floor(image.max(0)).astype(int), [width - 1, height - 1])
            if (lo > hi).any():
                continue
            x, y = np.meshgrid(np.arange(lo[0], hi[0] + 1), np.arange(lo[1], hi[1] + 1))
            a, b, c = image
            determinant = (b[1] - c[1]) * (a[0] - c[0]) + (c[0] - b[0]) * (a[1] - c[1])
            if abs(determinant) < 1e-10:
                continue
            u = ((b[1] - c[1]) * (x - c[0]) + (c[0] - b[0]) * (y - c[1])) / determinant
            v = ((c[1] - a[1]) * (x - c[0]) + (a[0] - c[0]) * (y - c[1])) / determinant
            inside = (u >= -1e-9) & (v >= -1e-9) & (u + v <= 1 + 1e-9)
            inverse_z = u / vertices[0, 2] + v / vertices[1, 2] + (1 - u - v) / vertices[2, 2]
            z = np.divide(1., inverse_z, out=np.full_like(inverse_z, np.inf), where=inverse_z > 0)
            yy, xx = y[inside], x[inside]
            zz = z[inside]
            closer = zz < depth[yy, xx]
            yy, xx, zz = yy[closer], xx[closer], zz[closer]
            if not len(yy):
                continue
            camera_points = np.column_stack(((xx - camera_matrix[0, 2]) / camera_matrix[0, 0] * zz,
                                             (yy - camera_matrix[1, 2]) / camera_matrix[1, 1] * zz, zz))
            world_points = transform(camera_points, world_from_camera)
            local = ((world_points >= roi[:3] - 1e-9).all(1)
                     & (world_points <= roi[3:] + 1e-9).all(1))
            depth[yy, xx] = zz
            class_image[yy, xx] = np.where(local, label, 255)
            instance_image[yy, xx] = np.where(local, instance, -1)
    return class_image, instance_image, depth


def sample_surfaces(triangles, labels, instances, spacing=.05, seed=7):
    """Fixed stratified area samples; weights preserve visual-surface area."""
    rng = np.random.default_rng(seed)
    points, classes, ids, weights = [], [], [], []
    for triangle, label, instance in zip(triangles, labels, instances):
        area = np.linalg.norm(np.cross(triangle[1] - triangle[0], triangle[2] - triangle[0])) / 2
        count = max(1, int(np.ceil(area / spacing ** 2)))
        r, s = rng.random((2, count))
        u = np.sqrt(r)
        points.append((1 - u[:, None]) * triangle[0] + (u * (1 - s))[:, None] * triangle[1]
                      + (u * s)[:, None] * triangle[2])
        classes.extend([label] * count)
        ids.extend([instance] * count)
        weights.extend([area / count] * count)
    return {'points_world': np.concatenate(points), 'labels': np.asarray(classes, dtype=np.int16),
            'instances': np.asarray(ids, dtype=np.int16), 'area_weights': np.asarray(weights)}


def evaluate_surface(probability, covered, labels, weights=None):
    """Native eight-class probabilities; absent predictions count as false negatives."""
    labels = np.asarray(labels)
    area_weighted = weights is not None
    weights = np.ones(len(labels)) if weights is None else np.asarray(weights)
    prediction = np.where(covered, probability.argmax(1), -1)
    per_class = {}
    for number, name in REFERENCE_CLASSES.items():
        gt, hit = labels == number, prediction == number
        union = float(weights[gt | hit].sum())
        per_class[name] = {'reference_samples': int(gt.sum()),
                           'IoU': float(weights[gt & hit].sum() / union) if union else None}
        if area_weighted:
            per_class[name]['reference_area_m2'] = float(weights[gt].sum())
    selected = np.flatnonzero(covered)
    p, y, w = probability[selected], labels[selected], weights[selected]
    ious = [x['IoU'] for x in per_class.values() if x['IoU'] is not None]
    return {'reference_samples': len(labels), 'covered_samples': len(selected),
            'coverage': float(weights[covered].sum() / weights.sum()),
            'OA_full_domain': float(weights[prediction == labels].sum() / weights.sum()),
            'mIoU_five_classes': float(np.mean(ious)) if ious else None,
            'NLL_on_covered': float(np.average(-np.log(np.clip(p[np.arange(len(y)), y], 1e-12, 1)), weights=w)) if len(y) else None,
            'Brier_on_covered': float(np.average(np.sum((p - np.eye(8)[y]) ** 2, axis=1), weights=w)) if len(y) else None,
            'per_class': per_class,
            'predictions_in_absent_door_shelf_bed': int(np.isin(prediction, [2, 5, 6]).sum())}
